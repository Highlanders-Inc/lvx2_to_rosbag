#!/usr/bin/env python3
# coding: utf-8

import rclpy
from rclpy.serialization import serialize_message
import rosbag2_py
import struct
import argparse
from sensor_msgs.msg import PointCloud2, PointField, Imu
from std_msgs.msg    import Header
from sensor_msgs_py import point_cloud2
from dataclasses import dataclass, field
from builtin_interfaces.msg import Time

from lvx2_parser import LVX2_PARSER


# converter
class LVX2_to_ROSBAG2(object):
    # constructor
    def __init__( self, 
                  in_file:str, 
                  out_file:str, 
                  pc2_topic:str='/livox/lidar', 
                  imu_topic:str='/livox/imu',
                  pc2_frame_id:str='livox_frame' ):
        # initialize parameters
        self._in_file      = in_file
        self._out_file     = out_file
        self._pc2_topic    = pc2_topic
        self._imu_topic    = imu_topic
        self._pc2_frame_id = pc2_frame_id

        print(f'Converting {in_file} to {out_file}')
        print(f'PointCloud2 topic: {pc2_topic}')
        print(f'IMU topic: {imu_topic}')
        print(f'Frame ID: {pc2_frame_id}')
        
        # Parse LVX2 file
        self._lvx2 = LVX2_PARSER( in_file=self._in_file )
        if not self._lvx2._frames:
            print('No frames found in LVX2 file')
            return

        # create ROSBAG file
        storage_options = rosbag2_py.StorageOptions(
            uri        = self._out_file,
            storage_id = 'sqlite3'
        )
        converter_options = rosbag2_py.ConverterOptions(
            input_serialization_format  = 'cdr',
            output_serialization_format = 'cdr'
        )
        
        self._bag = rosbag2_py.SequentialWriter()
        self._bag.open(storage_options, converter_options)
        
        # PointCloud2 topic definition
        _topic_info_pc2 = rosbag2_py.TopicMetadata(
            name                 = self._pc2_topic,
            type                 = 'sensor_msgs/msg/PointCloud2',
            serialization_format = 'cdr'
        )
        self._bag.create_topic(_topic_info_pc2)
        
        # IMU topic definition
        _topic_info_imu = rosbag2_py.TopicMetadata(
            name                 = self._imu_topic,
            type                 = 'sensor_msgs/msg/Imu',
            serialization_format = 'cdr'
        )
        self._bag.create_topic(_topic_info_imu)
        
        print('Topics created successfully')
        
        # PointCloud2 fields
        self._fields = [
            PointField( name='x',            offset= 0, datatype=PointField.FLOAT32, count=1 ),
            PointField( name='y',            offset= 4, datatype=PointField.FLOAT32, count=1 ),
            PointField( name='z',            offset= 8, datatype=PointField.FLOAT32, count=1 ),
            PointField( name='reflectivity', offset=12, datatype=PointField.FLOAT32, count=1 ),
            PointField( name='tag',          offset=16, datatype=PointField.UINT32,  count=1 )
        ]

        # Convert frames
        self._convert_frames()

    def _convert_frames(self):
        """Convert all frames to ROS messages"""
        i = 0
        _frm_size = len(self._lvx2._frames)
        
        total_points = 0
        total_imu = 0
        
        for _frm in self._lvx2._frames:
            i = i + 1
            if i % 100 == 0 or i == _frm_size:
                print(f'Processing frames ({i}/{_frm_size})')

            # Create common timestamp and header
            _timestamp = Time()
            _timestamp.sec = int(_frm.timestamp)
            _timestamp.nanosec = int((_frm.timestamp - _timestamp.sec) * 1e9)
            _header = Header()
            _header.stamp = _timestamp
            _header.frame_id = self._pc2_frame_id

            # Convert PointCloud data
            if _frm.packages:
                self._convert_pointcloud(_frm, _header)
                total_points += 1
                
            # Convert IMU data (use latest IMU in frame)
            if _frm.imu_packages:
                self._convert_imu(_frm, _header)
                total_imu += 1

        print(f'Conversion complete!')
        print(f'PointCloud frames: {total_points}')
        print(f'IMU frames: {total_imu}')
        print(f'Output saved to: {self._out_file}')

    def _convert_pointcloud(self, frame, header):
        """Convert pointcloud frame to PointCloud2 message"""
        _points_with_fields = []
        
        # Collect all points from packages in this frame
        for _pkg in frame.packages:
            for _p in _pkg.points:
                _points_with_fields.append([
                    _p.x, 
                    _p.y, 
                    _p.z, 
                    float(_p.reflectivity),  # Convert to float for PointField
                    _p.tag
                ])
        
        if not _points_with_fields:
            return
        
        # Create PointCloud2 message
        _pc2 = point_cloud2.create_cloud(
            header=header, 
            fields=self._fields, 
            points=_points_with_fields
        )
        
        # Write to bag
        self._bag.write(
            self._pc2_topic, 
            serialize_message(_pc2), 
            int(frame.timestamp * 1e9)
        )

    def _convert_imu(self, frame, header):
        """Convert IMU frame to Imu message"""
        # Use the latest IMU package in the frame
        _imu_pkg = max(frame.imu_packages, key=lambda x: x.header.timestamp)
        _imu_data = _imu_pkg.imu
        
        if _imu_data is None:
            return
        
        # Create IMU message
        _imu_msg = Imu()
        _imu_msg.header = header
        
        # Angular velocity
        _imu_msg.angular_velocity.x = _imu_data.angular_velocity_x
        _imu_msg.angular_velocity.y = _imu_data.angular_velocity_y
        _imu_msg.angular_velocity.z = _imu_data.angular_velocity_z
        
        # Linear acceleration
        _imu_msg.linear_acceleration.x = _imu_data.linear_acceleration_x
        _imu_msg.linear_acceleration.y = _imu_data.linear_acceleration_y
        _imu_msg.linear_acceleration.z = _imu_data.linear_acceleration_z
        
        # Orientation (Mid-360 doesn't provide, set to identity)
        _imu_msg.orientation.x = 0.0
        _imu_msg.orientation.y = 0.0
        _imu_msg.orientation.z = 0.0
        _imu_msg.orientation.w = 1.0
        
        # Covariance matrices (set to zero for now)
        _imu_msg.orientation_covariance = [0.0] * 9
        _imu_msg.angular_velocity_covariance = [0.0] * 9
        _imu_msg.linear_acceleration_covariance = [0.0] * 9
        
        # Use IMU-specific timestamp if available, otherwise frame timestamp
        imu_timestamp = _imu_data.timestamp if _imu_data.timestamp > 0 else frame.timestamp
        self._bag.write(
            self._imu_topic, 
            serialize_message(_imu_msg), 
            int(imu_timestamp * 1e9)
        )

    # destructor
    def __del__(self):
        if hasattr(self, '_bag'):
            self._bag.close()


# main function
def main(args=None):
    _parser = argparse.ArgumentParser(description="Convert LVX2 to ROS2 bag file")
    _parser.add_argument('--in_file',      type=str, help='input lvx2 file',    required=True)
    _parser.add_argument('--out_file',     type=str, help='output rosbag2 file', required=True)
    _parser.add_argument('--pc2_topic',    type=str, help='PointCloud2 topic name', default='/livox/lidar')
    _parser.add_argument('--imu_topic',    type=str, help='IMU topic name', default='/livox/imu')
    _parser.add_argument('--pc2_frame_id', type=str, help='PointCloud2 frame name', default='livox_frame')
    _args = _parser.parse_args(args)

    _input_file   = _args.in_file
    _output_file  = _args.out_file
    _pc2_topic    = _args.pc2_topic
    _imu_topic    = _args.imu_topic
    _pc2_frame_id = _args.pc2_frame_id

    try:
        bag = LVX2_to_ROSBAG2(
            in_file=_input_file, 
            out_file=_output_file, 
            pc2_topic=_pc2_topic, 
            imu_topic=_imu_topic,
            pc2_frame_id=_pc2_frame_id
        )
    except Exception as e:
        print(f'Error during conversion: {e}')
        return 1
    
    return 0


# entry point
if( __name__ == '__main__' ):
    exit(main())