from os import path
from xml.etree import ElementTree
from ament_index_python.packages import get_package_share_directory

executor_types = ['single-threaded', 'multi-threaded', 'events-cbg']

# Executable and arguments of each container before Lyrical, keyed by (executor_type, isolated)
legacy_containers = {
    ('single-threaded', False): ('component_container', []),
    ('multi-threaded', False): ('component_container_mt', []),
    ('events-cbg', False): ('component_container_events_cbg', []),
    ('single-threaded', True): ('component_container_isolated', []),
    ('multi-threaded', True): ('component_container_isolated', ['--use_multi_threaded_executor']),
}

def component_container(executor_type: str, isolated: bool = False) -> tuple[str, list[str]]:
    if executor_type not in executor_types:
        raise ValueError(f'Unknown executor type {executor_type!r}, expected one of {executor_types}')

    # rclcpp_components 32 (Lyrical) merged the containers into component_container, older ones ignore its options
    package_xml = path.join(get_package_share_directory('rclcpp_components'), 'package.xml')
    if int(ElementTree.parse(package_xml).findtext('version').split('.')[0]) >= 32:
        return 'component_container', ['--executor-type', executor_type] + (['--isolated'] if isolated else [])

    if (executor_type, isolated) not in legacy_containers:
        raise ValueError(f'No {executor_type} isolated container before ROS 2 Lyrical')

    return legacy_containers[executor_type, isolated]
