"""Apply drive ceilings and CAD-scale fingertip clearance to the assembly layer."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
from micromani_motion import JointMotion
from micromani_lerobot_schema import CONTROL_ORDER, GRIPPER_MAP, JOINT_LIMITS

ROOT = Path(__file__).resolve().parents[1]

def configure_range(stage):
    articulation = stage.GetPrimAtPath('/micromanipulator/root_joint')
    articulation.AddAppliedSchema('PhysxArticulationAPI')
    articulation.CreateAttribute('physxArticulation:enabledSelfCollisions',Sdf.ValueTypeNames.Bool,custom=False).Set(True)
    # A single convex hull fills the cut-outs in these stage and wrist bodies.
    # Bind the distance field on the CAD mesh itself, exactly once per body.
    for side in ('left','right'):
        for index in range(7):
            link = f'link{index}_{side}'
            subtree = stage.GetPrimAtPath(f'/micromanipulator/{link}/collisions')
            for prim in Usd.PrimRange(subtree):
                if not prim.IsA(UsdGeom.Mesh):
                    if prim.HasAPI(UsdPhysics.CollisionAPI):
                        prim.RemoveAPI(UsdPhysics.CollisionAPI)
                        prim.RemoveAPI(UsdPhysics.MeshCollisionAPI)
                    continue
                UsdPhysics.CollisionAPI.Apply(prim)
                UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr('sdf')
                prim.AddAppliedSchema('PhysxSDFMeshCollisionAPI')
                prim.CreateAttribute('physxSDFMeshCollision:sdfResolution',Sdf.ValueTypeNames.Float,custom=False).Set(384.)
                prim.CreateAttribute('physxSDFMeshCollision:sdfSubgridResolution',Sdf.ValueTypeNames.Int,custom=False).Set(6)
                prim.AddAppliedSchema('PhysxCollisionAPI')
                prim.CreateAttribute('physxCollision:contactOffset',Sdf.ValueTypeNames.Float,custom=False).Set(1e-5)
                prim.CreateAttribute('physxCollision:restOffset',Sdf.ValueTypeNames.Float,custom=False).Set(0.)
    axes = ET.parse(ROOT/'urdf/微纳机器人URDF.urdf').getroot()
    for name, speed in zip(CONTROL_ORDER,JointMotion.velocity):
        for joint_name in GRIPPER_MAP.get(name,(name,)):
            joint = stage.GetPrimAtPath('/micromanipulator/joints/'+joint_name)
            limit = math.degrees(speed) if joint.IsA(UsdPhysics.RevoluteJoint) else speed
            joint.AddAppliedSchema('PhysxJointAPI')
            joint.CreateAttribute('physxJoint:maxJointVelocity',Sdf.ValueTypeNames.Float,custom=False).Set(limit)
            if name not in GRIPPER_MAP:
                continue
            UsdPhysics.PrismaticJoint(joint).CreateUpperLimitAttr().Set(JOINT_LIMITS[name][1])
            node = axes.find(f"joint[@name='{joint_name}']")
            link = node.find('child').get('link')
            axis = Gf.Vec3d(*map(float,node.find('axis').get('xyz').split()))
            # The two supplied STL surfaces overlap at q=0. A 1 µm body-local
            # offset on each finger clears both tips without changing joint limits.
            for branch in ('visuals','collisions'):
                xf = UsdGeom.Xformable(stage.GetPrimAtPath('/micromanipulator/'+link+'/'+branch))
                ops = xf.GetOrderedXformOps()
                key = 'xformOp:translate:jawClearance'
                op = next((o for o in ops if o.GetOpName()==key),None)
                if op is None:
                    op = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble,'jawClearance')
                    xf.SetXformOpOrder([op,*ops],xf.GetResetXformStack())
                op.Set(axis*1e-6)
