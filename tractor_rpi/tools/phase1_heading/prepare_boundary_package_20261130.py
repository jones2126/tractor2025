"""2026-11-30: preserve previously driven boundary geometry for IMU Auto test.

Offline preparation only. Does not install services, start control or grant
blade authority. Al requested this boundary, 5 s allowance and 0.5 m/s cap.
"""
from pathlib import Path
import hashlib
import json
import math

ROOT=Path(__file__).resolve().parents[3]
BASE=ROOT/'field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans'
SOURCE=BASE/'20260928_outer_perimeter_field_test/generated/62_Collins_outer_perimeter_field_test_1mps_20260928.txt'
AUDIT=SOURCE.with_name(SOURCE.stem+'_audit.csv')
OUT=BASE/'20261130_IMU_BOUNDARY_AUTO_DRAFT_UNTESTED'

def digest(p):return hashlib.sha256(p.read_bytes().replace(b'\r\n',b'\n')).hexdigest()

def main():
    assert digest(SOURCE)=='b47660b4c74d5e26ca5d9448f069fd7193c068cf62e3c0b62d5c083d9aed4d64'
    OUT.mkdir(parents=True,exist_ok=True)
    (OUT/'mission.txt').write_bytes(SOURCE.read_bytes())
    points=[list(map(float,line.split())) for line in SOURCE.read_text().splitlines() if line.strip() and not line.startswith('#')]
    lat0=math.radians(points[0][0])
    length=sum(math.hypot((b[0]-a[0])*110540,(b[1]-a[1])*111320*math.cos(lat0)) for a,b in zip(points,points[1:]))
    manifest=dict(status='DRAFT - UNTESTED IN THE FIELD',created='2026-11-30',
        source=str(SOURCE.relative_to(ROOT)).replace('\\','/'),source_sha256=digest(SOURCE),
        route_sha256=digest(OUT/'mission.txt'),audit_source=str(AUDIT.relative_to(ROOT)).replace('\\','/'),
        audit_sha256=digest(AUDIT),waypoints=len(points),length_m=length,
        geometry='Byte-identical full boundary used by November 4/11 Auto package; no new coordinates or lookaheads',
        maximum_speed_mps=1.0,assisted_speed_cap_mps=.5,assisted_limit_s=5.,blades='OFF',
        position_requirement='RTK Fixed; no encoder position assistance',
        assisted_auto_approved=True,approval_scope='Al November 30: reuse previously driven boundary for supervised Auto heading-assistance/CTE test; 5 s and 0.5 m/s during assistance',
        field_clearance='Operator re-inspects original route, start and obstacles before motion; no new swept-envelope survey',
        primary_measure='route_cross_track_err_m with heading source, actual output and steering feedback',
        legacy_corridor='Existing 2 m supervisor threshold on legacy lookahead lateral-error field unchanged; it is not surveyed obstacle clearance',
        commissioning='Not field validated; no unattended or blade authorization')
    (OUT/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps(manifest,indent=2))

if __name__=='__main__':main()
