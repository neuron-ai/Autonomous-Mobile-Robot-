import os
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch import LaunchDescription, LaunchService
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction

def is_true(value):
    return str(value).lower() in ('1', 'true', 'yes', 'on')

def launch_setup(context):
    start_camera = LaunchConfiguration('start_camera', default='false')
    start_camera_arg = DeclareLaunchArgument('start_camera', default_value='false')

    camera_topic = LaunchConfiguration('camera_topic')
    camera_topic_arg = DeclareLaunchArgument(
        'camera_topic',
        default_value='/camera/camera/color/image_raw')

    conf = LaunchConfiguration('conf', default=0.6).perform(context)
    conf_arg = DeclareLaunchArgument('conf', default_value=conf)

    display = LaunchConfiguration('display')
    display_arg = DeclareLaunchArgument('display', default_value='false')

    auto_start = LaunchConfiguration('auto_start')
    auto_start_arg = DeclareLaunchArgument('auto_start', default_value='true')

    enable_3d = LaunchConfiguration('enable_3d', default='true')
    enable_3d_arg = DeclareLaunchArgument('enable_3d', default_value='true')

    enable_memory = LaunchConfiguration('enable_memory', default='true')
    enable_memory_arg = DeclareLaunchArgument('enable_memory', default_value='true')

    depth_topic = LaunchConfiguration('depth_topic')
    depth_topic_arg = DeclareLaunchArgument(
        'depth_topic',
        default_value='/camera/camera/aligned_depth_to_color/image_raw')

    camera_info_topic = LaunchConfiguration('camera_info_topic')
    camera_info_topic_arg = DeclareLaunchArgument(
        'camera_info_topic',
        default_value='/camera/camera/aligned_depth_to_color/camera_info')

    detections_topic = LaunchConfiguration('detections_topic')
    detections_topic_arg = DeclareLaunchArgument(
        'detections_topic',
        default_value='/yolo/object_detect')

    min_depth = LaunchConfiguration('min_depth')
    min_depth_arg = DeclareLaunchArgument('min_depth', default_value='0.15')

    max_depth = LaunchConfiguration('max_depth')
    max_depth_arg = DeclareLaunchArgument('max_depth', default_value='6.0')

    target_frame = LaunchConfiguration('target_frame')
    target_frame_arg = DeclareLaunchArgument('target_frame', default_value='map')

    tf_timeout = LaunchConfiguration('tf_timeout')
    tf_timeout_arg = DeclareLaunchArgument('tf_timeout', default_value='0.1')

    objects_3d_topic = LaunchConfiguration('objects_3d_topic')
    objects_3d_topic_arg = DeclareLaunchArgument(
        'objects_3d_topic',
        default_value='/yolo_depth_node/objects_3d')

    memory_frame = LaunchConfiguration('memory_frame')
    memory_frame_arg = DeclareLaunchArgument('memory_frame', default_value='map')

    memory_merge_distance = LaunchConfiguration('memory_merge_distance')
    memory_merge_distance_arg = DeclareLaunchArgument('memory_merge_distance', default_value='0.35')

    memory_max_age = LaunchConfiguration('memory_max_age')
    memory_max_age_arg = DeclareLaunchArgument('memory_max_age', default_value='60.0')

    model_name = LaunchConfiguration('model_name', default='yolo11n').perform(context)
    model_name_arg = DeclareLaunchArgument('model_name', default_value=model_name)

    garbage_names = ['BananaPeel','BrokenBones','CigaretteEnd','DisposableChopsticks','Ketchup','Marker','OralLiquidBottle','Plate','PlasticBottle','StorageBattery','Toothbrush', 'Umbrella']
    traffic_names = ['go', 'right', 'park', 'red', 'green', 'crosswalk']
    yolo_names = [
        "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train",
        "truck", "boat", "traffic light", "fire hydrant", "stop sign", "parking meter",
        "bench", "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear",
        "zebra", "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase",
        "frisbee", "skis", "snowboard", "sports ball", "kite", "baseball bat",
        "baseball glove", "skateboard", "surfboard", "tennis racket", "bottle",
        "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
        "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut",
        "cake", "chair", "couch", "potted plant", "bed", "dining table", "toilet",
        "tv", "laptop", "mouse", "remote", "keyboard", "cell phone", "microwave",
        "oven", "toaster", "sink", "refrigerator", "book", "clock", "vase",
        "scissors", "teddy bear", "hair drier", "toothbrush"
    ]

    if 'garbage' in model_name:
        model_classes_names = garbage_names
        model_detect_method = 'obb'
    elif 'traffic' in  model_name:
        model_classes_names = traffic_names
        model_detect_method = 'detect'
    else:
        model_classes_names = yolo_names
        model_detect_method = 'detect'


    yolo_node = Node(
        package='robot_perception',
        executable='yolo_node',
        output='screen',
        parameters=[{
            'image_topic': camera_topic,
            'classes':  model_classes_names,
            'engine': "/ssd/robot_ws/src/robot_perception/models/yolo11n.pt",
            'conf': conf,
            'task': model_detect_method,
            'auto_start': ParameterValue(auto_start, value_type=bool),
            'display': ParameterValue(display, value_type=bool)}]
    )

    yolo_depth_node = Node(
        package='robot_perception',
        executable='yolo_depth_node',
        output='screen',
        parameters=[{
            'detections_topic': detections_topic,
            'depth_topic': depth_topic,
            'camera_info_topic': camera_info_topic,
            'min_depth': ParameterValue(min_depth, value_type=float),
            'max_depth': ParameterValue(max_depth, value_type=float),
            'target_frame': target_frame,
            'tf_timeout': ParameterValue(tf_timeout, value_type=float),
        }]
    )

    semantic_object_memory_node = Node(
        package='robot_perception',
        executable='semantic_object_memory',
        output='screen',
        parameters=[{
            'objects_topic': objects_3d_topic,
            'memory_frame': memory_frame,
            'merge_distance': ParameterValue(memory_merge_distance, value_type=float),
            'max_age': ParameterValue(memory_max_age, value_type=float),
        }]
    )

    launch_actions = [
        conf_arg,
        model_name_arg,
        start_camera_arg,
        camera_topic_arg,
        display_arg,
        auto_start_arg,
        enable_3d_arg,
        enable_memory_arg,
        depth_topic_arg,
        camera_info_topic_arg,
        detections_topic_arg,
        min_depth_arg,
        max_depth_arg,
        target_frame_arg,
        tf_timeout_arg,
        objects_3d_topic_arg,
        memory_frame_arg,
        memory_merge_distance_arg,
        memory_max_age_arg,
    ]

    if is_true(start_camera.perform(context)):
        try:
            peripherals_package_path = get_package_share_directory('peripherals')
        except PackageNotFoundError as exc:
            raise RuntimeError(
                'start_camera:=true requires the Rosorin peripherals package. '
                'For laptop testing, leave start_camera:=false and run your own camera node.'
            ) from exc

        launch_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(peripherals_package_path, 'launch/depth_camera.launch.py')))
        )

    launch_actions.append(yolo_node)
    if is_true(enable_3d.perform(context)):
        launch_actions.append(yolo_depth_node)
    if is_true(enable_memory.perform(context)):
        launch_actions.append(semantic_object_memory_node)
    return launch_actions

def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function = launch_setup)
    ])

if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
