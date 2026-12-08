from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    defaults={'status_topic':('/restaurant_test/status',str),'command_topic':('/restaurant/voice_cmd',str),'tables':('1',str),'use_microphone':('true',bool),'use_tts':('true',bool),'use_llm':('true',bool),'test_input':('false',bool),'tts_engine':('piper',str),'tts_model':('~/.local/share/nia/voices/en_US-lessac-medium.onnx',str),'tts_rate':('140',int),'tts_length_scale':('1.18',float),'alsa_device':('default',str),'piper_executable':('piper',str),'config_file':('',str)}
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v[0]) for k,v in defaults.items()]+[Node(package='restaurant_voice_agent',executable='nia',output='screen',parameters=[{k:ParameterValue(LaunchConfiguration(k),value_type=v[1]) for k,v in defaults.items()}])])
