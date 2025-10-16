# launch/launch.py
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def launch_setup(context, *args, **kwargs):
    with_driver = LaunchConfiguration('with_driver').perform(context) == 'true'
    port   = LaunchConfiguration('port').perform(context)

    method = LaunchConfiguration('method')
    zmin   = LaunchConfiguration('zmin')
    zmax   = LaunchConfiguration('zmax')

    gp_res    = LaunchConfiguration('gp_res')
    gp_minpts = LaunchConfiguration('gp_minpts')
    gp_slope  = LaunchConfiguration('gp_slope')
    gp_thick  = LaunchConfiguration('gp_thick')
    gp_zmin   = LaunchConfiguration('gp_zmin')
    gp_zmax   = LaunchConfiguration('gp_zmax')
    rm_floor  = LaunchConfiguration('rm_floor')

    ceil_en    = LaunchConfiguration('ceil_en')
    ceil_zmin  = LaunchConfiguration('ceil_zmin')
    ransac_dist= LaunchConfiguration('ransac_dist')
    ransac_iter= LaunchConfiguration('ransac_iter')
    ransac_eps = LaunchConfiguration('ransac_eps')

    sor_en  = LaunchConfiguration('sor_en');  sor_k   = LaunchConfiguration('sor_k');  sor_std = LaunchConfiguration('sor_std')
    cl_en   = LaunchConfiguration('cl_en');   cl_tol  = LaunchConfiguration('cl_tol'); cl_min  = LaunchConfiguration('cl_min'); cl_max = LaunchConfiguration('cl_max')

    imu_topic = LaunchConfiguration('imu_topic')
    align_gravity = LaunchConfiguration('align_gravity')

    rviz_cfg = PathJoinSubstitution([ get_package_share_directory('unitree_lidar_ros2'), 'rviz', 'view.rviz' ])

    nodes = []
    if with_driver:
        nodes.append(Node(
            package='unitree_lidar_ros2',
            executable='unitree_lidar_ros2_node',
            name='unitree_lidar_ros2_node',
            output='screen',
            parameters=[{
                'port': port,
                'rotate_yaw_bias': 0.0,
                'range_scale': 0.001,
                'range_bias': 0.0,
                'range_max': 50.0,
                'range_min': 0.0,
                'cloud_frame': 'unilidar_lidar',
                'cloud_topic': '/unilidar/cloud',
                'cloud_scan_num': 18,
                'imu_frame': 'unilidar_imu',
                'imu_topic': '/unilidar/imu',
            }],
            respawn=True, respawn_delay=2.0
        ))

    nodes.append(Node(
        package='unitree_lidar_ros2',
        executable='cloud_filter_node',
        name='cloud_filter_node',
        output='screen',
        parameters=[{
            'input_topic': '/unilidar/cloud',
            'output_topic': '/unilidar/cloud_noground',

            'method': method,
            'z_keep_min': zmin,
            'z_keep_max': zmax,

            # IMU 對齊（新增）
            'align_gravity': align_gravity,
            'imu_topic': imu_topic,

            # grid-plane
            'gp_remove_floor': rm_floor,
            'gp_grid_res': gp_res,
            'gp_cell_min_pts': gp_minpts,
            'gp_max_slope_deg': gp_slope,
            'gp_max_thickness': gp_thick,
            'gp_floor_z_min': gp_zmin,
            'gp_floor_z_max': gp_zmax,

            # ceiling RANSAC
            'ceiling_ransac_enable': ceil_en,
            'ceiling_z_min':         ceil_zmin,
            'ransac_dist_thresh':    ransac_dist,
            'ransac_max_iterations': ransac_iter,
            'ransac_eps_deg':        ransac_eps,

            # 後處理
            'sor_enable': sor_en,
            'sor_mean_k': sor_k,
            'sor_stddev_mul': sor_std,
            'cluster_enable': cl_en,
            'cluster_tolerance': cl_tol,
            'cluster_min_size': cl_min,
            'cluster_max_size': cl_max,
        }],
        respawn=True, respawn_delay=2.0
    ))

    nodes.append(Node(package='rviz2', executable='rviz2', name='rviz2', arguments=['-d', rviz_cfg], output='screen'))
    return nodes

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('with_driver', default_value=TextSubstitution(text='true')),
        DeclareLaunchArgument('port',        default_value=TextSubstitution(text='/dev/ttyUSB0')),

        DeclareLaunchArgument('method', default_value=TextSubstitution(text='gridplane')),
        DeclareLaunchArgument('zmin',   default_value=TextSubstitution(text='-0.30')),
        DeclareLaunchArgument('zmax',   default_value=TextSubstitution(text='2.50')),

        # IMU 對齊（新增）
        DeclareLaunchArgument('imu_topic',     default_value=TextSubstitution(text='/unilidar/imu')),
        DeclareLaunchArgument('align_gravity', default_value=TextSubstitution(text='true')),

        DeclareLaunchArgument('rm_floor', default_value=TextSubstitution(text='true')),
        DeclareLaunchArgument('gp_res',   default_value=TextSubstitution(text='0.35')),
        DeclareLaunchArgument('gp_minpts',default_value=TextSubstitution(text='35')),
        DeclareLaunchArgument('gp_slope', default_value=TextSubstitution(text='12.0')),
        DeclareLaunchArgument('gp_thick', default_value=TextSubstitution(text='0.08')),
        DeclareLaunchArgument('gp_zmin',  default_value=TextSubstitution(text='-0.50')),
        DeclareLaunchArgument('gp_zmax',  default_value=TextSubstitution(text='0.60')),

        DeclareLaunchArgument('ceil_en',    default_value=TextSubstitution(text='true')),
        DeclareLaunchArgument('ceil_zmin',  default_value=TextSubstitution(text='1.40')),
        DeclareLaunchArgument('ransac_dist',default_value=TextSubstitution(text='0.11')),
        DeclareLaunchArgument('ransac_iter',default_value=TextSubstitution(text='200')),
        DeclareLaunchArgument('ransac_eps', default_value=TextSubstitution(text='12.0')),

        DeclareLaunchArgument('sor_en',  default_value=TextSubstitution(text='false')),
        DeclareLaunchArgument('sor_k',   default_value=TextSubstitution(text='24')),
        DeclareLaunchArgument('sor_std', default_value=TextSubstitution(text='1.0')),
        DeclareLaunchArgument('cl_en',   default_value=TextSubstitution(text='false')),
        DeclareLaunchArgument('cl_tol',  default_value=TextSubstitution(text='0.15')),
        DeclareLaunchArgument('cl_min',  default_value=TextSubstitution(text='30')),
        DeclareLaunchArgument('cl_max',  default_value=TextSubstitution(text='100000')),

        OpaqueFunction(function=launch_setup)
    ])
