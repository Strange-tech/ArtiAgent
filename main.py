# Learn Harness the Hard Way

import json
import time
import os
import subprocess
import sys
from pathlib import Path

# Schema version stamped on the emitted result (keep in sync with BaseAgent/contract).
SCHEMA_VERSION = 1

from provider import PROVIDERS, get_provider, image_path_to_data_url
from basic_tools import ReadFileTool, WriteFileTool, EditFileTool, ListFilesTool, BashTool, restore
from tools.compile import CompileModelTool
from tools.probe import ProbeModelTool
from tools.swept_bbox import SweptBboxTool
from tools.scene_constraints import CheckSceneConstraintsTool
from tools.find_examples import FindExamplesTool
from agent.bbox import compute_model_swept_bbox, compute_rest_bbox
from registry_layer import Registry
from session_layer import new_session_file, load_session
from budget import effective_context_window, estimate_tokens, check_budget, BUDGET_FRACTION
from compression import compact_keep_budget, compact
from memory import compose_system_prompt
from skill_layer import discover_skills
from subagent_layer import SubAgentTool, dispatch_tool_calls, can_fan_out, MAX_PARALLEL_SUB_AGENTS
from agent.prompts import load_system_prompt_text, load_sdk_docs_reference
from agent.structurer import MAX_STRUCTURE_WORDS, should_structure, structure_task
from agent.persistence import write_success_record, fork_context
from skill_layer import SkillTool


# The Windows console defaults to GBK (cp936). Model output is full of Unicode
# math symbols (→ ✓ ≈ − ⌀ ² ³ …) that are outside GBK. Writing those as GBK bytes
# then re-decoding as UTF-8 (what the tool-capture layer and the session log do)
# produces U+FFFD mojibake; and a raw GBK console would raise UnicodeEncodeError.
# Reconfigure stdio to emit UTF-8 (matching the log + capture layer), replacing any
# still-unencodable character instead of crashing.
for _stream in (sys.stdout, sys.stderr):
    _reconfigure = getattr(_stream, "reconfigure", None)
    if _reconfigure is not None:
        _reconfigure(encoding="utf-8", errors="replace")


def ensure_model_scaffold() -> None:
	model_path = Path("model.py")
	if model_path.exists():
		model_path.unlink()
	scaffold = Path(__file__).with_name("scaffold.py")
	model_path.write_text(scaffold.read_text(encoding="utf-8"), encoding="utf-8")

def print_help() -> None:
	lines = []
	lines.append("Usage: python main.py --task <text> [options]")
	lines.append("")
	lines.append("Generate an articulated 3D object by editing model.py.")
	lines.append("")
	lines.append("Options:")
	lines.append("  -h, --help                 Show this help and exit")
	lines.append("  --task <text>               The user request (required)")
	lines.append("  --provider <name>           LLM provider: deepseek | openai | qwen")
	lines.append("                              default: $PROVIDER or 'deepseek'")
	lines.append("  --model <id>                Override the model id (highest priority)")
	lines.append("  --image <path>              Optional reference image (requires provider vision)")
	lines.append("  --emit-result <path>        Dump result JSON (asset_dir + swept_bbox) to <path>")
	lines.append("  --box <cx,cy,cz>,<w,h,l>[,<rx,ry,rz>]  Hard size constraint (front +z, up +y)")
	lines.append("  --structure <mode>          When to expand the prompt: always | auto | never")
	lines.append("                              default: 'auto' (expand prompts <= 8 words)")
	lines.append("  --max-rounds <n>            Maximum agent rounds before stopping (default: 100)")
	lines.append("                              pass 'unlimited' (or 0) for no round limit")
	lines.append("  --placement-request <path>  Structured constraints for an asset edit")
	lines.append("  --edit <record_id>          Edit (fork) an existing record with a new task")
	lines.append("  --reason <mode>           With --edit: 'creation' (default) or 'fix_bugs'")
	lines.append("                              'fix_bugs' distills this edit into a reusable skill")
	lines.append("  -c <session_id>             Resume a previous session (task via --task)")
	lines.append("  -restore <path>             Restore a backed-up model.py from .trash/")
	lines.append("  --review                    After the run, run the self-improvement reviewer on this session")
	lines.append("")
	lines.append("Providers and defaults:")
	for name, spec in PROVIDERS.items():
		lines.append(f"  {name}:")
		lines.append(f"    default_model          = {spec.default_model}")
		lines.append(f"    base_url               = {spec.base_url}")
		lines.append(f"    api_key_env            = {spec.api_key_env}")
		lines.append(f"    max_tokens             = {spec.max_tokens}")
		lines.append(f"    supports_image_content = {spec.supports_image_content}")
		lines.append(f"    extra_body             = {spec.extra_body}")
	lines.append("")
	lines.append("Model selection priority:")
	lines.append("  --model  >  {NAME}_MODEL  >  MODEL (deepseek or openai)  >  default_model")
	lines.append("")
	lines.append("Auto-structure:")
	lines.append("  --structure always   always expand the prompt into a design brief")
	lines.append(f"  --structure auto     expand prompts with <= {MAX_STRUCTURE_WORDS} words")
	lines.append("  --structure never    never expand (default)")
	lines.append("  The brief is generated by agent/structurer.py before the agent loop.")
	lines.append("")
	lines.append("Environment variables:")
	lines.append("  PROVIDER            default provider ('deepseek')")
	lines.append("  OPENAI_API_KEY      API key for OpenAI and legacy DeepSeek")
	lines.append("  DASHSCOPE_API_KEY   Qwen API key")
	lines.append("  DEEPSEEK_MODEL      DeepSeek model override")
	lines.append("  OPENAI_MODEL        OpenAI model override")
	lines.append("  QWEN_MODEL          Qwen model override")
	lines.append("  MODEL               generic model override (OpenAI or DeepSeek)")
	lines.append("  DEEPSEEK_BASE_URL   DeepSeek endpoint override")
	lines.append("  QWEN_BASE_URL       Qwen endpoint override")
	lines.append("  OPENAI_BASE_URL     OpenAI API base URL (also used by the legacy DeepSeek configuration)")
	print("\n".join(lines))

def _run_review(session_id: str) -> None:
	review_script = Path(__file__).resolve().parent / "agent" / "review.py"
	print(f"[review] running reviewer on session {session_id} ...", file=sys.stderr)
	try:
		subprocess.run([sys.executable, str(review_script), "--session", session_id])
	except Exception as e:
		print(f"[review] reviewer failed to run: {e}", file=sys.stderr)

def _run_fix_bugs(parent_id: str, child_id: str, task: str, session_id: str) -> None:
	review_script = Path(__file__).resolve().parent / "agent" / "review.py"
	print(f"[fix-bugs] distilling skill from edit {parent_id} -> {child_id} ...", file=sys.stderr)
	try:
		subprocess.run([
			sys.executable, str(review_script),
			"--fix-bugs", "--parent", parent_id, "--child", child_id,
			"--task", task, "--session", session_id,
		])
	except Exception as e:
		print(f"[fix-bugs] skill distillation failed to run: {e}", file=sys.stderr)

def _emit_result(path, asset_dir, center=None, rpy=None, rest_bbox=None, swept_bbox=None):
	try:
		p = Path(path).expanduser().resolve()
		p.parent.mkdir(parents=True, exist_ok=True)
		def _bb(b):
			b = b or {"center": (0.0, 0.0, 0.0), "dims": (0.0, 0.0, 0.0)}
			return {
				"center": [round(float(v), 6) for v in b["center"]],
				"dims": [round(float(v), 6) for v in b["dims"]],
			}
		payload = {
			"schema_version": SCHEMA_VERSION,
			"asset_dir": str(asset_dir),
			"center": [round(float(v), 6) for v in (center or (0.0, 0.0, 0.0))],
			"rpy": [round(float(v), 6) for v in (rpy or (0.0, 0.0, 0.0))],
			"rest_bbox": _bb(rest_bbox),
			"swept_bbox": _bb(swept_bbox),
		}
		p.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
		print(f"[emit-result] wrote {p}", file=sys.stderr)
	except Exception as e:
		print(f"[emit-result] failed: {e}", file=sys.stderr)


def _parse_box(arg):
	# Parse --box '<cx,cy,cz>,<w,h,l>[,<rx,ry,rz>]' (rpy optional) or a JSON object.
	s = arg.strip()
	if s.startswith("{"):
		try:
			obj = json.loads(s)
		except json.JSONDecodeError as e:
			raise ValueError(f"--box JSON invalid: {e}")
		return _normalize_box(obj.get("center"), obj.get("dims"), obj.get("rpy", (0.0, 0.0, 0.0)))
	parts = [p.strip() for p in s.split(",")]
	if len(parts) < 6:
		raise ValueError("--box must be '<cx,cy,cz>,<w,h,l>[,<rx,ry,rz>]' or JSON {center,dims,rpy}")
	center = parts[0:3]
	dims = parts[3:6]
	rpy = parts[6:9] if len(parts) >= 9 else ("0", "0", "0")
	return _normalize_box(center, dims, rpy)


def _normalize_box(center, dims, rpy):
	try:
		center = [float(v) for v in center]
		dims = [float(v) for v in dims]
		rpy = [float(v) for v in rpy]
	except (TypeError, ValueError) as e:
		raise ValueError(f"--box values must be numbers: {e}")
	if len(center) != 3 or len(dims) != 3 or len(rpy) != 3:
		raise ValueError("--box center/dims/rpy must each have 3 numbers")
	if any(v <= 0 for v in dims):
		raise ValueError("--box dims must be positive")
	return {"center": center, "dims": dims, "rpy": rpy}


def _box_constraint_text(box):
	cx, cy, cz = box["center"]
	w, h, l = box["dims"]
	rx, ry, rz = box["rpy"]
	return chr(10).join([
		"<box_constraint>",
		f"Reference box from the layout (--box): target dims (w x h x l) = ({w} x {h} x {l}) centred at ({cx}, {cy}, {cz}), orientation rpy = ({rx}, {ry}, {rz}).",
		"This is a SOFT reference, not a hard fit. Author the object at its natural size with its geometric centre at the world origin (0,0,0), in the canonical y-up world frame (x = width, y = up/height, z = front/depth). The Box/Cylinder/Origin primitives are already in this y-up frame; only mesh_from_cadquery takes a CadQuery z-up shape and the SDK converts it to y-up automatically. Do NOT apply any offset or rotation; do NOT call fit_to_box.",
		"The scene placement (translation to ({cx}, {cy}, {cz}) and rotation rpy) is applied separately by the renderer - the model only supplies the canonical geometry.",
		"After each compile, the harness reports the delta between this reference box and the object's actual box (position/scale/rotation). Analyze whether the actual box is acceptable; if not, adjust the model and recompile.",
		"</box_constraint>",
	])


def _relation_constraint_text(relation):
	if not relation:
		return ""
	rel = relation.strip()
	if "mounted" in rel.lower():
		note = ("This object is MOUNTED on the wall/ceiling. Do NOT generate a base, stand, or legs. "
			"Give it a flat back (wall) or a hanging cord/rod (ceiling) instead.")
	else:
		note = ("This object RESTS ON TOP of %s. Give it a flat, stable bottom so it sits level "
			"on that surface; do not add unnecessary legs." % rel)
	return "<relation_constraint>\n" + note + "\n</relation_constraint>"


def _emit_with_bboxes(emit_result, record_dir, repo_root, box=None, *, preserve_frame=False):
	rest_bbox = {"center": (0.0, 0.0, 0.0), "dims": (0.0, 0.0, 0.0)}
	swept_bbox = {"center": (0.0, 0.0, 0.0), "dims": (0.0, 0.0, 0.0)}
	try:
		c, d = compute_rest_bbox(Path("model.py"), asset_root=Path(".bbox_tmp"))
		rest_bbox = {"center": c, "dims": d}
	except Exception as e:
		print(f"[rest-bbox] failed: {e}", file=sys.stderr)
	try:
		c, d = compute_model_swept_bbox(Path("model.py"), asset_root=Path(".bbox_tmp"))
		swept_bbox = {"center": c, "dims": d}
	except Exception as e:
		print(f"[swept-bbox] failed: {e}", file=sys.stderr)
	if box and not any(rest_bbox["dims"]):
		rest_bbox = {"center": (0.0, 0.0, 0.0), "dims": box["dims"]}
	if box and not any(swept_bbox["dims"]):
		swept_bbox = {"center": (0.0, 0.0, 0.0), "dims": box["dims"]}
	if not preserve_frame:
		# deterministic functional-front fix (no LLM): detect + bake into URDF + rotate bboxes
		try:
			from agent.front_detect import front_fix_from_model_path
			_record_id = Path(record_dir).name
			_urdf = repo_root / "data" / "cache" / "record_materialization" / _record_id / "model.urdf"
			_fix = front_fix_from_model_path(Path("model.py"), _urdf, rest_bbox, swept_bbox, asset_root=Path(".bbox_tmp"))
			if _fix.get("applied"):
				rest_bbox = _fix["rest_bbox"]
				swept_bbox = _fix["swept_bbox"]
				print(f"[front-fix] corrected functional front by {_fix['correction_yaw']:.0f}deg", file=sys.stderr)
			elif _fix.get("correction_yaw") is not None:
				print("[front-fix] functional front already +z", file=sys.stderr)
			else:
				print("[front-fix] no functional_front declaration, skipped", file=sys.stderr)
		except Exception as e:
			print(f"[front-fix] skipped: {e}", file=sys.stderr)
	placement_center = box["center"] if box else (0.0, 0.0, 0.0)
	placement_rpy = box["rpy"] if box else (0.0, 0.0, 0.0)
	_emit_result(emit_result, record_dir, center=placement_center, rpy=placement_rpy, rest_bbox=rest_bbox, swept_bbox=swept_bbox)


def main():
	if "-h" in sys.argv[1:] or "--help" in sys.argv[1:]:
		print_help()
		sys.exit(0)
	if len(sys.argv) < 2:
		print("Usage: python main.py --task 'your task'", file=sys.stderr)
		sys.exit(1)
	if len(sys.argv) == 3 and sys.argv[1] == "-restore":
		sys.exit(restore(sys.argv[2]))

	# -- parse flags (--provider, --model, --image, --structure, --max-rounds); remaining args are positional --
	provider_name = os.environ.get("PROVIDER", "deepseek")
	model_override = None
	image_path = None
	emit_result = None
	structure_mode = "never"
	max_rounds = 100
	edit_record_id = None
	task = None
	lineage = None
	review_requested = False
	reason = "creation"
	box_arg = None
	placement_request_path = None
	relation_arg = None
	positional = []
	i = 0
	raw_args = sys.argv[1:]
	while i < len(raw_args):
		a = raw_args[i]
		if a in ("--provider", "--model", "--image", "--emit-result", "--structure", "--max-rounds", "--edit", "--task", "--reason", "--box", "--relations", "--placement-request"):
			if i + 1 >= len(raw_args):
				print(f"Usage: {a} <value>", file=sys.stderr)
				sys.exit(1)
			if a == "--provider":
				provider_name = raw_args[i + 1]
			elif a == "--model":
				model_override = raw_args[i + 1]
			elif a == "--image":
				image_path = raw_args[i + 1]
			elif a == "--emit-result":
				emit_result = raw_args[i + 1]
			elif a == "--structure":
				# structure_mode = raw_args[i + 1]
				structure_mode = "never"
			elif a == "--edit":
				edit_record_id = raw_args[i + 1]
			elif a == "--placement-request":
				placement_request_path = raw_args[i + 1]
			elif a == "--task":
				task = raw_args[i + 1]
			elif a == "--reason":
				reason = raw_args[i + 1]
			elif a == "--box":
				box_arg = raw_args[i + 1]
			elif a == "--relations":
				relation_arg = raw_args[i + 1]
			else:
				max_rounds = raw_args[i + 1]
			i += 2
			continue
		if a == "--review":
			review_requested = True
			i += 1
			continue
		if a.startswith("--provider="):
			provider_name = a.split("=", 1)[1]
		elif a.startswith("--model="):
			model_override = a.split("=", 1)[1]
		elif a.startswith("--image="):
			image_path = a.split("=", 1)[1]
		elif a.startswith("--emit-result="):
			emit_result = a.split("=", 1)[1]
		elif a.startswith("--structure="):
			structure_mode = a.split("=", 1)[1]
		elif a.startswith("--edit="):
			edit_record_id = a.split("=", 1)[1]
		elif a.startswith("--placement-request="):
			placement_request_path = a.split("=", 1)[1]
		elif a.startswith("--task="):
			task = a.split("=", 1)[1]
		elif a.startswith("--max-rounds="):
			max_rounds = a.split("=", 1)[1]
		elif a.startswith("--reason="):
			reason = a.split("=", 1)[1]
		elif a.startswith("--box="):
			box_arg = a.split("=", 1)[1]
		elif a.startswith("--relations="):
			relation_arg = a.split("=", 1)[1]
		else:
			positional.append(a)
		i += 1

	structure_mode = structure_mode.strip().lower()
	if structure_mode not in ("always", "auto", "never"):
		print(f"Error: --structure must be one of always|auto|never, got {structure_mode!r}", file=sys.stderr)
		sys.exit(1)
	# --max-rounds accepts a positive integer (bounded) or 'unlimited'/'0' (no bound).
	_unlimited_tokens = {"unlimited", "none", "inf", "infinity", "0"}
	if isinstance(max_rounds, str) and max_rounds.strip().lower() in _unlimited_tokens:
		max_rounds = None
	else:
		try:
			max_rounds = int(max_rounds)
		except (TypeError, ValueError):
			print(f"Error: --max-rounds must be a positive integer or 'unlimited', got {max_rounds!r}", file=sys.stderr)
			sys.exit(1)
		if max_rounds <= 0:
			print(f"Error: --max-rounds must be a positive integer or 'unlimited', got {max_rounds}", file=sys.stderr)
			sys.exit(1)

	reason = reason.strip().lower()
	if reason not in ("creation", "fix_bugs"):
		print(f"Error: --reason must be one of creation|fix_bugs, got {reason!r}", file=sys.stderr)
		sys.exit(1)
	placement_request = None
	if placement_request_path:
		try:
			placement_request_path = Path(placement_request_path).resolve()
			placement_request = json.loads(placement_request_path.read_text(encoding="utf-8"))
			if not edit_record_id or placement_request["source_record"] != edit_record_id or placement_request["kind"] != "asset_edit":
				raise ValueError("The placement request must match the parent asset edit record.")
		except (OSError, ValueError, TypeError, KeyError) as error:
			print(f"Invalid placement request: {error}", file=sys.stderr)
			sys.exit(1)
	if reason == "fix_bugs" and not edit_record_id:
		print("Error: --reason fix_bugs requires --edit <record_id>", file=sys.stderr)
		sys.exit(1)
	box = None
	if box_arg:
		try:
			box = _parse_box(box_arg)
		except ValueError as e:
			print(f"Error: {e}", file=sys.stderr)
			sys.exit(1)
		print(f"[Box constraint: center={box['center']} dims={box['dims']} rpy={box['rpy']}]", file=sys.stderr)
	relation = relation_arg.strip() if relation_arg else None
	if relation:
		print(f"[Relation: {relation}]", file=sys.stderr)

	try:
		provider = get_provider(provider_name, model=model_override)
	except ValueError as e:
		print(e, file=sys.stderr)
		sys.exit(1)
	print(f"[Provider: {provider.name} |model={provider.model} |{provider.base_url}]", file=sys.stderr)

	# -- optional reference image: require provider vision support before proceeding --
	if image_path:
		if not provider.spec.supports_image_content:
			print(
				f"Error: provider {provider.name!r} does not support image input "
				f"(supports_image_content=False)",
				file=sys.stderr,
			)
			sys.exit(1)
		img_path = Path(image_path).expanduser().resolve()
		if not img_path.is_file():
			print(f"Error: image file not found: {img_path}", file=sys.stderr)
			sys.exit(1)
		image_path = str(img_path)
		print(f"[Image: {img_path}]", file=sys.stderr)
	
	repo_root = Path(__file__).resolve().parent
	_, designer_prompt = load_system_prompt_text("designer_system_prompt.txt", 
		provider="deepseek", sdk_package="sdk")
	sdk_docs = load_sdk_docs_reference(repo_root, sdk_package="sdk")
	skills = discover_skills()
	runtime_guidance = (
		"<runtime_task_guidance>\n"
		"- Read the current `model.py` before editing.\n"
		"- Author the object with its geometric centre at the world origin (0,0,0), in canonical y-up / +z-forward orientation (front +z, up +y). Do NOT apply any position offset or rotation; the scene placement is applied separately by the renderer.\n"
		"- Author the object so its FUNCTIONAL FRONT faces +z (the side a person faces/interacts with: a chair's seat opening, a monitor's screen, a clock's face, a drawer's opening). Name such parts semantically (e.g. `screen`, `face`, `dial`, `seat`, `backrest`, `drawer`, `door`) so downstream tooling can recognize them.\n"
		"- After building, DECLARE the ACTUAL facing of the functional front by setting `object_model.meta['functional_front']` to one of '+z' / '-z' / '+x' / '-x' (report the real direction in YOUR geometry, e.g. a chair whose seat opening ended up at -z declares '-z').\n"
		"- Keep the total part count low (hard limit 64; aim <= 40). Merge repeated features into fewer parts: a keyboard is ONE housing + a few key rows (NOT ~100 individual keycaps), a drawer is ONE box (NOT per-wall panels).\n"
		"- SDK docs are read with `read_file` using the virtual paths in the preloaded quickstart "
		"index (e.g. docs/sdk/references/core-types.md, docs/sdk/references/articulated-object.md, "
        "docs/sdk/references/geometry/hinges.md).\n"
		"- Start with a realism-first structure plan. Use one coherent scaffold when the real object "
		"needs layered bodies, hollow forms, mechanisms, or repeated features; otherwise make small "
		"focused edits.\n"
		"- Write a complete, compilable `model.py` in your FIRST `write_file` call (build the whole "
		"articulated object, not a stub), then iterate with small `edit_file` changes.\n"
		"- Do NOT probe CadQuery or the SDK with one-off `bash python -c` commands. Author geometry directly "
		"in `model.py`; `compile_model` reports API and usage errors for you.\n"
		"- Treat visual realism as part of the deliverable: make the object read clearly as the "
		"requested thing, with believable proportions, silhouette, colors/materials, and major visible "
		"surface treatment.\n"
		"- Run `compile_model` to check your latest revision.\n"
		"- If compile is clean and the model already satisfies the realism/mechanism brief, conclude.\n"
		"</runtime_task_guidance>"
	)
	system_note = designer_prompt + "\n\n" + sdk_docs + "\n\n" + runtime_guidance
	if box:
		system_note += "\n\n" + _box_constraint_text(box)
	if relation:
		system_note += "\n\n" + _relation_constraint_text(relation)

	if skills:
		system_note += (
			"\n\n<skill_guidance>\n"
			"A list of reusable skills is under '# Available skill' near the end of this prompt. "
			"Before authoring geometry that uses a CadQuery/SDK API (e.g. text, fillet, shell, loft, sweep, boolean), "
			"load the matching skill with the `skill` tool first: skills capture correct API signatures that are "
			"costly to rediscover by trial and error.\n"
			"</skill_guidance>"
		)

	if edit_record_id:
		system_note += """
			<edit_guidance>
			This is an edit request for an existing Articraft asset. The parent model.py has already been staged as the editable starting file. Treat that staged code as the current asset source, preserve the parts that still satisfy the original object, and make the smallest coherent set of changes needed for the new user request. Do not assume prior conversation history is available; use the staged code and this edit prompt as the source of truth.
			</edit_guidance>"""

	scene_check = CheckSceneConstraintsTool(placement_request_path) if placement_request else None
	if placement_request:
		support_axis = placement_request["anchor"].get("normal_axis", 2)
		support_frame = (
			"Use local Z=0 as the fixed support plane and +Z into the room. "
			if support_axis == 2 else
			"Use Y up and +Z as the functional front. The placer aligns the bottom of the fixed support geometry to the horizontal surface. "
		)
		system_note += (
			"\n<fixed_mount_frame>\n"
			+ support_frame +
			"This support-aware frame overrides the generic box-centering convention. "
			"Preserve the specified link geometry and local visual transforms. "
			"The reference bbox gives scale cues; it does not constrain the depth needed by movable parts. "
			"Use check_scene_constraints after compile_model and use its geometric evidence when selecting a final version. "
			"Connected moving and fixed solids should meet at the joint without large interpenetrating volumes. "
			"\n</fixed_mount_frame>"
		)
	tools = [ReadFileTool(), WriteFileTool(), EditFileTool(), BashTool(), CompileModelTool(box=box), ProbeModelTool(), SweptBboxTool(), FindExamplesTool()]
	if scene_check:
		tools.append(scene_check)
	if skills:
		tools.append(SkillTool(skills))
	sub_agent = SubAgentTool(provider, list(tools), skills)
	tools.append(sub_agent)
	reg = Registry(*tools)
	system_note += compose_system_prompt(skills)

	resume_id = ""
	if positional:
		if positional[0] == "-c":
			if len(positional) < 2:
				print("Usage: python main.py -c <session_id> --task 'your task'", file=sys.stderr)
				sys.exit(1)
			resume_id = positional[1]
		else:
			print(f"Unexpected argument: {positional[0]}", file=sys.stderr)
			sys.exit(1)
	if not task or not task.strip():
		print("Usage: python main.py --task 'your task'  (--task is required)", file=sys.stderr)
		sys.exit(1)

	raw_prompt = task

	if resume_id:
		try:
			sess = load_session(resume_id)
		except (OSError, ValueError) as e:
			print(f"Error: Failed to restore session: {e}", file=sys.stderr)
			sys.exit(1)
		print(f"Resume session {sess.id}", file=sys.stderr)
	else:
		try:
			sess = new_session_file([{"role": "system", "content": system_note}])
		except OSError as e:
			print(f"Error: Failed to create session: {e}", file=sys.stderr)
			sys.exit(1)
		print(f"Create session {sess.id}", file=sys.stderr)

	window = effective_context_window(provider.model)
	pre_estimate = estimate_tokens(sess.history)
	print(f"[Window: {provider.model} ->{window} tokens (Estimate before first request: {pre_estimate} tokens)]", file=sys.stderr)
	if pre_estimate >= window * BUDGET_FRACTION:
		print(f"[!] Estimated restored history is approaching budget limit. Noting this before sending requests - the actual value will be known after the first round response.", file=sys.stderr)

	# -- structure terse prompts into a short design brief before the agent loop --
	should_expand = structure_mode == "always" or (
		structure_mode == "auto" and should_structure(task)
	)
	if should_expand:
		try:
			brief = structure_task(provider, task, image_path=image_path)
		except Exception as e:
			print(f"Warning: structuring failed, using original prompt: {e}", file=sys.stderr)
		else:
			if brief:
				task = f"{task}\n\n<design_brief>\n{brief}\n</design_brief>"
				print(f"[Structured brief added{' (image-grounded)' if image_path else ''}]", file=sys.stderr)
	if box:
		task = f"{task}\n\n{_box_constraint_text(box)}"
	if relation:
		task += "\n\n" + _relation_constraint_text(relation)

	if placement_request:
		keys = ("preserve_links", "remove_links", "feature_link", "views", "anchor", "free_support_half",
		        "extend_from_support", "sliding_access", "passages", "neighbor_motions")
		context = {key: placement_request[key] for key in keys if key in placement_request}
		if placement_request.get("extend_from_support"):
			motion = (
				"Use two active joints in a serial chain, a prismatic joint extending along +Z, followed by an upright swivel. "
				"At zero both joints must stow the assembly close to the wall and face the ordinary view. "
				"Extend first, then rotate to the alternate view without entering the reserved aisle. "
				"Use separate simple geometry for the mounting plate, slide and bracket so their collision proxies do not bridge empty space. "
			)
		elif placement_request.get("sliding_access"):
			motion = (
				"Retain the original body and shelf geometry. Replace the swinging leaves with sliding panels driven by limited prismatic joints. "
				"Keep the panels on separate depth tracks in front of the body, close the front at zero, and leave a usable opening at full travel. "
			)
		else:
			motion = (
				"Use one limited swivel joint so the first view works at zero and the alternate view is reachable. "
				"Keep the reserved part of a support surface free at all joint states when requested. "
			)
		task += (
			"\n\nAuthor in meters, Y-up. " + support_frame +
			"Preserve the named geometry in its original link-local coordinates, visual origins and scale. "
			"Adjust joint origins to place it and remove obsolete links and their old tests. "
			+ motion +
			"Use compile_model and check_scene_constraints, and revise based on their geometric witnesses. "
			"The anchor and eyes below are in world coordinates. Do not bake that transform into the asset.\n"
			+ json.dumps(context, ensure_ascii=False)
		)
	if image_path:
		user_content = [
			{"type": "text", "text": task},
			{"type": "image_url", "image_url": {"url": image_path_to_data_url(image_path)}},
		]
	else:
		user_content = task
	sess.history.append({"role": "user", "content": user_content})
	sess.save()

	if edit_record_id:
		parent_text, lineage = fork_context(repo_root, edit_record_id)
		if parent_text is None:
			print(f"Error: record not found or has no active model.py: {edit_record_id}", file=sys.stderr)
			sys.exit(1)
		Path("model.py").write_text(parent_text, encoding="utf-8")
		print(f"[Edit: forked from {edit_record_id}]", file=sys.stderr)
	else:
		ensure_model_scaffold()

	tool_call_total = 0
	compile_attempt_total = 0

	def _persist_record():
		return write_success_record(
			repo_root=repo_root,
			prompt=raw_prompt,
			provider=provider.name,
			model_id=provider.model,
			image_path=image_path,
			max_turns=max_rounds,
			lineage=lineage,
			turn_count=round_no,
			tool_call_count=tool_call_total,
			compile_attempt_count=compile_attempt_total,
		)

	round_no = 0
	while max_rounds is None or round_no < max_rounds:
		round_no += 1

		round_start = time.perf_counter()
		try:
			r = provider.send(sess.history, reg.definitions())
		except Exception as e:
			print(e, file=sys.stderr)
			sys.exit(1)
		print(f"[round {round_no} took {time.perf_counter() - round_start:.2f}s]", file=sys.stderr)
		
		choice = r["choices"][0]
		msg = choice["message"]
		sess.history.append(msg)
		sess.save()

		u = r.get("usage") or {}
		cached = (u.get("prompt_tokens_details") or {}).get("cached_tokens", 0)
		
		if check_budget(u.get("prompt_tokens", 0), window):
			trigger = int(window * BUDGET_FRACTION)
			keep_budget = compact_keep_budget(window, trigger)
			try:
				rebuilt, folded = compact(provider, sess.history, keep_budget)
			except Exception as e:
				print(f"Warning: Compression failed, continuing with uncompressed history: {e}", file=sys.stderr)
			else:
				if folded > 0:
					print(f"[Compression: folded the preceding {folded} messages into one summary, {len(sess.history)} entries ->{len(rebuilt)} entries]", file=sys.stderr)
					sess.history = rebuilt
					sess.force_rewrite = True
				else:
					print("[Compression: Insufficient complete user messages for folding, skipping this round]", file=sys.stderr)


		if choice.get("finish_reason") != "tool_calls":
			print(msg.get("content") or "", flush=True)
			print(f"\n[round {round_no}] |Last turn input {u.get('prompt_tokens', 0)} tokens, cached {cached} tokens"
                  f" |finish_reason={choice.get('finish_reason')}]", file=sys.stderr)
			if scene_check:
				scene_check.restore_export_candidate()
			_record_id, _record_dir = _persist_record()
			print(f"[record: {_record_id}]", file=sys.stderr)
			print(f"[record dir: {_record_dir}]", file=sys.stderr)
			if emit_result:
				_emit_with_bboxes(emit_result, _record_dir, repo_root, box, preserve_frame=bool(placement_request))
			if review_requested:
				_run_review(sess.id)
			if edit_record_id and reason == "fix_bugs":
				_run_fix_bugs(edit_record_id, _record_id, raw_prompt, sess.id)
			return

		tool_calls = msg.get("tool_calls") or []
		tool_call_total += len(tool_calls)
		compile_attempt_total += sum(
			1 for tc in tool_calls if (tc.get("function") or {}).get("name") == "compile_model"
		)
		if can_fan_out(tool_calls):
			print(f"[round {round_no} fan-out: {len(tool_calls)} sub-agents, "
				f"max {MAX_PARALLEL_SUB_AGENTS} slots]", file=sys.stderr)
		sess.history.extend(dispatch_tool_calls(reg, round_no, tool_calls))
		sess.save()
		if scene_check and emit_result:
			if scene_check.last_verified is not None:
				print("[scene constraints] exporting the verified model", file=sys.stderr)
				break
			if scene_check.layout_candidate is not None:
				print("[scene constraints] returning a placement conflict to BaseAgent", file=sys.stderr)
				break
	else:
		print(f"Reached max round limit of {max_rounds}, stopped.", file=sys.stderr)
	can_export = scene_check is not None and scene_check.restore_export_candidate()
	_record_id, _record_dir = _persist_record()
	print(f"[record: {_record_id}]", file=sys.stderr)
	print(f"[record dir: {_record_dir}]", file=sys.stderr)
	if emit_result:
		_emit_with_bboxes(emit_result, _record_dir, repo_root, box, preserve_frame=bool(placement_request))
	if review_requested:
		_run_review(sess.id)
	if edit_record_id and reason == "fix_bugs":
		_run_fix_bugs(edit_record_id, _record_id, raw_prompt, sess.id)
	if not can_export:
		sys.exit(1)


if __name__ == "__main__":
	start = time.perf_counter()
	try:
		main()
	finally:
		print(f"[Elapsed: {time.perf_counter() - start:.2f}s]", file=sys.stderr)
