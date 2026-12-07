"""SOFA Framework (SofaPython3) Drop-In Deformable Silicone Suturing Scene.

Uses the exact same volumetric tetrahedral mesh (silicone_pad_incised.msh) and provisional
Shore 10A material parameters (deformable_silicone_fem.yaml) as the Jetson native 3D FEM node,
and communicates over the identical ROS 2 co-simulation topics (/cosim/*).

Run on an x86_64 workstation (or Jetson with SOFA + SofaPython3 built from source):
  runSofa -l SofaPython3 src/surgisuture_simulation/sofa/silicone_suturing_sofa.py
"""

import os
import yaml


def createScene(rootNode):
    """Build the SOFA TetrahedronFEMForceField scene for SURGISUTURE AI."""
    sim_dir = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    cfg_path = os.path.join(sim_dir, 'config', 'deformable_silicone_fem.yaml')
    msh_path = os.path.join(sim_dir, 'models', 'silicone_skin', 'fem', 'silicone_pad_incised.msh')

    with open(cfg_path, 'r', encoding='utf-8') as f:
        cfg = yaml.safe_load(f)['silicone_fem']

    mat = cfg['material']
    z_fixed = float(cfg['bottom_z_m'])

    rootNode.dt = 0.01
    rootNode.gravity = [0.0, 0.0, -9.81]

    # Required SOFA plugins
    rootNode.addObject('RequiredPlugin', pluginName=[
        'Sofa.Component.IO.Mesh',
        'Sofa.Component.LinearSolver.Iterative',
        'Sofa.Component.Mass',
        'Sofa.Component.ODESolver.Backward',
        'Sofa.Component.SolidMechanics.FEM.Elastic',
        'Sofa.Component.StateContainer',
        'Sofa.Component.Topology.Container.Dynamic',
        'Sofa.Component.Constraint.Projective',
        'Sofa.Component.Collision.Detection.Algorithm',
        'Sofa.Component.Collision.Detection.Intersection',
        'Sofa.Component.Collision.Geometry',
        'Sofa.Component.Collision.Response.Contact',
        'Sofa.Component.Visual',
    ])

    rootNode.addObject('DefaultAnimationLoop')
    rootNode.addObject('CollisionPipeline')
    rootNode.addObject('BruteForceBroadPhase')
    rootNode.addObject('BVHNarrowPhase')
    rootNode.addObject('MinProximityIntersection', alarmDistance=0.004, contactDistance=0.001)
    rootNode.addObject('CollisionResponse', response='PenalityContactForceField')

    # Deformable Silicone Pad Node (165.56 x 116.75 x 10.0 mm + split-node incision)
    pad = rootNode.addChild('SiliconePadFEM')
    pad.addObject('EulerImplicitSolver', rayleighStiffness=mat['rayleigh_damping_beta'], rayleighMass=0.1)
    pad.addObject('CGLinearSolver', iterations=40, tolerance=1e-6, threshold=1e-6)
    pad.addObject('MeshGmshLoader', name='tetLoader', filename=msh_path)
    pad.addObject('TetrahedronSetTopologyContainer', name='topo', src='@tetLoader')
    pad.addObject('TetrahedronSetGeometryAlgorithms', template='Vec3d')
    pad.addObject('MechanicalObject', name='dofs', template='Vec3d', src='@tetLoader')
    pad.addObject('MeshMatrixMass', massDensity=mat['density_kg_m3'], topology='@topo')
    pad.addObject(
        'TetrahedronFEMForceField',
        name='FEM',
        method='large',  # Co-rotational 3D tetrahedral FEM
        youngModulus=mat['youngs_modulus_pa'],
        poissonRatio=mat['poissons_ratio'],
    )
    # Fix bottom face (z = 0.070 m) bonded to surgical fixture
    pad.addObject(
        'BoxROI',
        name='bottomROI',
        box=[0.20, -0.15, z_fixed - 0.001, 0.50, 0.10, z_fixed + 0.001],
        drawBoxes=True,
    )
    pad.addObject('FixedProjectiveConstraint', indices='@bottomROI.indices')
    pad.addObject('TriangleCollisionModel')

    # Kinematic Surgical Needle Proxy (driven by ROS 2 /suturing/needle_pose via SofaPython3 controller)
    needle = rootNode.addChild('SurgicalNeedleProxy')
    needle.addObject('MechanicalObject', name='needleDof', template='Rigid3d', position=[0.310, 0.165, 0.106, 0, 0, 0, 1])
    needle.addObject('SphereCollisionModel', radius=0.001)

    return rootNode
