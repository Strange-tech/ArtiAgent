"""Read a host-prepared comparison and commit one verified, unchanged candidate."""
import hashlib
import json
import shutil
import tempfile
from pathlib import Path

from verification.step_motion import read_json


def fingerprint(folder):
    return {str(f.relative_to(folder)):hashlib.sha256(f.read_bytes()).hexdigest()
            for f in sorted(folder.rglob('*')) if f.is_file()}


def eligible(review):
    return [key for key,row in review['options'].items() if row['status']=='repaired_in_tested_domain']


def rank(review):
    """Use three sampled silhouettes, then avoid added axial surface transitions.

    Differences below 0.05 percentage points of projected area form a tie.
    Volume is a final tie breaker. The raw measurements remain in the review.
    """
    options=eligible(review)
    if not options:return None
    rows=review['options']
    minimum=min(rows[k]['worst_outline_pct'] for k in options)
    tied=[k for k in options if rows[k]['worst_outline_pct']<=minimum+.05]
    return min(tied,key=lambda k:(rows[k]['extra_axial_stations'],rows[k]['worst_visible_pct'],
                                  rows[k]['changed_stock_mm3'],k))


def publish(folder, choice, rationale, actor):
    folder=Path(folder)
    manifest=read_json(folder/'review.json')
    if choice not in eligible(manifest):
        raise ValueError("Select a C2-verified option listed in the review")
    if not isinstance(rationale,str) or not rationale.strip():
        raise ValueError("Explain the geometry and appearance tradeoff")
    source=folder/'options'/choice
    if fingerprint(source)!=manifest['options'][choice]['fingerprint']:
        raise ValueError("Candidate changed after verification")
    target=folder/'selected'
    decision=dict(strategy=choice,rationale=rationale,actor=actor)
    if target.exists() and read_json(target/'decision.json')!=decision:
        raise ValueError("A choice is already recorded for this review")
    with tempfile.TemporaryDirectory(dir=folder) as temp:
        if not target.exists():
            staged=Path(temp)/'selected'
            shutil.copytree(source,staged)
            shutil.copy2(folder/'before.json',staged/'before.json')
            (staged/'decision.json').write_text(
                json.dumps(decision,ensure_ascii=False,indent=2), encoding="utf-8", newline="\n"
            )
            staged.rename(target)
        # The selected directory is authoritative, including after an interrupted write.
        if (target/'result.json').is_file():
            status=read_json(target/'result.json')
            status.update(strategy=choice,selected_directory='selected')
            summary=Path(temp)/'result.json'
            summary.write_text(json.dumps(status,indent=2,allow_nan=False)+'\n')
            summary.replace(folder/'result.json')
    return decision


def serve(folder):
    import sys
    root=Path(__file__).resolve().parents[2]
    vendor=root/'.local-bin/mcp'
    if vendor.is_dir():sys.path.insert(0,str(vendor))
    from mcp.server.fastmcp import FastMCP, Image
    app=FastMCP("ArtiAgent STEP repair review")
    folder=Path(folder).resolve()
    review=read_json(folder/'review.json')

    @app.tool()
    def manual():
        """Read the repair skill, verified scores and rejected strategies."""
        return dict(skill=(folder/'repair-skill.md').read_text(encoding="utf-8"),options={
            key:{k:v for k,v in row.items() if k!='fingerprint'}
            for key,row in review['options'].items()})

    @app.tool()
    def inspect_repair(strategy:str):
        """View matched sections with nearest points and the three appearance overlays."""
        if strategy not in review['options'] or 'appearance' not in review['options'][strategy]:
            raise ValueError("No rendered candidate for this strategy")
        directory=folder/'options'/strategy
        images=[directory/'sections.png',directory/'appearance.png']
        if (folder/'stop-forms.png').exists():images.append(folder/'stop-forms.png')
        return [Image(path=str(path)) for path in images]

    @app.tool()
    def choose_repair(strategy:str,rationale:str):
        """Record one verified choice with its visual and material tradeoff."""
        return publish(folder,strategy,rationale,'agent')

    app.run(transport='stdio')
