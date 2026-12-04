"""현재 저장소에서 펼친 URDF를 뷰어용 USD로 변환한다."""
import argparse
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument('urdf', type=Path)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
args.output.mkdir(parents=True, exist_ok=True)

from isaacsim import SimulationApp
app = SimulationApp({'headless': True})
try:
    from pxr import Sdf
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
    usd = URDFImporter(URDFImporterConfig(
        urdf_path=str(args.urdf.resolve()), usd_path=str(args.output.resolve() / 'converted'),
        merge_fixed_joints=True, fix_base=False, run_asset_transformer=False,
        joint_target_type={'wheel_.*': 'velocity', 'joint[1-4]': 'position', 'gripper_left_joint': 'position'},
        override_joint_stiffness={'wheel_.*': 0., 'joint[1-4]': 20., 'gripper_left_joint': 150.},
        override_joint_damping={'wheel_.*': 1., 'joint[1-4]': 1., 'gripper_left_joint': 5.},
    )).import_urdf()
    if not Sdf.Layer.FindOrOpen(usd).Export(str(args.output.resolve() / 'waffle.usda')):
        raise RuntimeError('로봇 USD 저장 실패')
    print('로봇 USD 변환 완료')
finally:
    app.close()
