

CAMERA_STAGE_PATH_LEFT = "/Robots/husky/d455/RSD455/Camera_OmniVision_OV9782_Left"
CAMERA_STAGE_PATH_RIGHT = "/Robots/husky/d455/RSD455/Camera_OmniVision_OV9782_Right"
CAMERA_STAGE_PATH_DEPTH = "/Robots/husky/d455/RSD455/Camera_Pseudo_Depth"
ROS_CAMERA_GRAPH_PATH = "/ROS_Camera"
BACKGROUND_STAGE_PATH = "/background"
BACKGROUND_USD_PATH = "/Isaac/Environments/Simple_Warehouse/warehouse_with_forklifts.usd"

import omni
import omni.graph.core as og
from omni.isaac.sensor import Camera
import omni.replicator.core as rep
import omni.syntheticdata._syntheticdata as sd
import omni.isaac.core.utils.numpy.rotations as rot_utils
import usdrt.Sdf
import numpy as np

def publish_camera_info(topic_name, frame_id):
   # Creating an on-demand push graph with cameraHelper nodes to generate ROS image publishers

    keys = og.Controller.Keys
    (ros_camera_graph, _, _, _) = og.Controller.edit(
        {
            "graph_path": ROS_CAMERA_GRAPH_PATH,
            "evaluator_name": "push",
            "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
        },
        {
            keys.CREATE_NODES: [
                ("OnTick", "omni.graph.action.OnTick"),
                ("createRenderProductLeft", "omni.isaac.core_nodes.IsaacCreateRenderProduct"),
                ("createRenderProductRight", "omni.isaac.core_nodes.IsaacCreateRenderProduct"),
                ("cameraHelperInfoLeft", "omni.isaac.ros2_bridge.ROS2CameraHelper"),
                ("cameraHelperInfoRight", "omni.isaac.ros2_bridge.ROS2CameraHelper"),

            ],
            keys.CONNECT: [
                ("OnTick.outputs:tick", "createRenderProductLeft.inputs:execIn"),
                ("OnTick.outputs:tick", "createRenderProductRight.inputs:execIn"),
                ("createRenderProductLeft.outputs:execOut", "cameraHelperInfoLeft.inputs:execIn"),
                ("createRenderProductRight.outputs:execOut", "cameraHelperInfoRight.inputs:execIn"),
                ("createRenderProductLeft.outputs:renderProductPath", "cameraHelperInfoLeft.inputs:renderProductPath"),
                ("createRenderProductRight.outputs:renderProductPath", "cameraHelperInfoRight.inputs:renderProductPath"),
                
            ],
            keys.SET_VALUES: [
                ("cameraHelperInfoLeft.inputs:frameId", frame_id),
                ("cameraHelperInfoLeft.inputs:topicName", topic_name+"/left"),
                ("cameraHelperInfoLeft.inputs:type", "camera_info"),
                ("cameraHelperInfoRight.inputs:frameId", frame_id),
                ("cameraHelperInfoRight.inputs:topicName", topic_name+"/right"),
                ("cameraHelperInfoRight.inputs:type", "camera_info"),
                ("createRenderProductLeft.inputs:cameraPrim", [usdrt.Sdf.Path(CAMERA_STAGE_PATH_LEFT)]),
                ("createRenderProductRight.inputs:cameraPrim", [usdrt.Sdf.Path(CAMERA_STAGE_PATH_RIGHT)]),
            ],
        },
    )

    # Run the ROS Camera graph once to generate ROS image publishers in SDGPipeline
    og.Controller.evaluate_sync(ros_camera_graph)
def set_camera(simulation_app):

    # Creating a Camera prim
    freq = 30
    camera_prim_left = Camera(prim_path=CAMERA_STAGE_PATH_LEFT,
                        resolution=(1024,1024),
                        orientation=rot_utils.euler_angles_to_quats(np.array([180, 148, 0]), degrees=True),
                        translation=np.array([-0.2,-0.15, 0.0]),
                        )
    
    camera_prim_left.set_projection_type("pinhole")
    camera_prim_left.set_lens_aperture(0)
    camera_prim_left.set_focus_distance(0)
    camera_prim_left.set_focal_length(886/10)
    
    camera_prim_left.initialize()
    camera_prim_left.set_horizontal_aperture(1024/10)

    camera_prim_right = Camera(prim_path=CAMERA_STAGE_PATH_RIGHT,
                        resolution=(1024,1024),
                        orientation=rot_utils.euler_angles_to_quats(np.array([180, 148, 0]), degrees=True),
                        translation=np.array([-0.2,0.15, 0.0]),
                        )
    
    camera_prim_right.set_projection_type("pinhole")
    camera_prim_right.set_lens_aperture(0)
    camera_prim_right.set_focus_distance(0)
    camera_prim_right.set_focal_length(886/10)
    

    camera_prim_right.initialize()
    camera_prim_right.set_horizontal_aperture(1024/10)


    ## Pseudo Depth Camera
    camera_prim_depth = Camera(prim_path=CAMERA_STAGE_PATH_DEPTH,
                        resolution=(1024,1024),
                        orientation=rot_utils.euler_angles_to_quats(np.array([180, 148, 0]), degrees=True),
                        translation=np.array([-0.2,0.0, 0.0]),
                        )
    
    camera_prim_depth.initialize()

    ## Orthographic Camera
    otho_camera = Camera(prim_path="/World/birds_eye_view",
                         resolution=(1024,1024),
                            orientation=rot_utils.euler_angles_to_quats(np.array([-90, 90, 90]), degrees=True),
                            translation=np.array([50,50, 50000]),
                        )
    otho_camera.initialize()
    otho_camera.set_projection_mode("orthographic")
    otho_camera.set_lens_aperture(0)
    otho_camera.set_focus_distance(0)
    otho_camera.set_focal_length(50/10)


    otho_camera.set_horizontal_aperture(100)


    ## LEFT CAMERA
    # The following code will link the camera's render product and publish the data to the specified topic name.
    render_product = camera_prim_left._render_product_path
    step_size = int(60/freq)
    topic_name = "img_left"
    queue_size = 1
    node_namespace = ""
    frame_id = "RSD455"

    rv = omni.syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(sd.SensorType.Rgb.name)
    writer = rep.writers.get(rv + "ROS2PublishImage")
    writer.initialize(
        frameId=frame_id,
        nodeNamespace=node_namespace,
        queueSize=queue_size,
        topicName=topic_name
    )
    writer.attach([render_product])

    # Set step input of the Isaac Simulation Gate nodes upstream of ROS publishers to control their execution rate
    gate_path = omni.syntheticdata.SyntheticData._get_node_path(
        rv + "IsaacSimulationGate", render_product
    )
    og.Controller.attribute(gate_path + ".inputs:step").set(step_size)

    ## RIGHT CAMERA
    # The following code will link the camera's render product and publish the data to the specified topic name.
    render_product = camera_prim_right._render_product_path
    step_size = int(60/freq)
    topic_name = "img_right"
    queue_size = 1
    node_namespace = ""
    frame_id = "RSD455"

    rv = omni.syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(sd.SensorType.Rgb.name)
    writer = rep.writers.get(rv + "ROS2PublishImage")
    writer.initialize(
        frameId=frame_id,
        nodeNamespace=node_namespace,
        queueSize=queue_size,
        topicName=topic_name
    )
    writer.attach([render_product])

    #ORTHOGONAL CAMERA
    render_product = otho_camera._render_product_path
    step_size = int(60/freq)
    topic_name = "bird_eye_view"
    queue_size = 1
    node_namespace = ""
    frame_id = "World"

    rv = omni.syntheticdata.SyntheticData.convert_sensor_type_to_rendervar(sd.SensorType.Rgb.name)
    writer = rep.writers.get(rv + "ROS2PublishImage")
    writer.initialize(
        frameId=frame_id,
        nodeNamespace=node_namespace,
        queueSize=queue_size,
        topicName=topic_name
    )
    writer.attach([render_product])





    publish_camera_info("camera_info", frame_id)
