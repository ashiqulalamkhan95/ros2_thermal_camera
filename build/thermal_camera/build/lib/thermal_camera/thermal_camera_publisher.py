#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
ROS2 node for publishing raw thermal camera data and recording to rosbag
"""

import rclpy
from rclpy.node import Node
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Image
from std_msgs.msg import Header
import rosbag2_py

from thermal_camera.uvctypes import *
import time
import numpy as np
import argparse

try:
    from queue import Queue
except ImportError:
    from Queue import Queue

BUF_SIZE = 2
q = Queue(BUF_SIZE)

def py_frame_callback(frame, userptr):
    """Callback function to capture raw thermal frames"""
    array_pointer = cast(frame.contents.data, POINTER(c_uint16 * (frame.contents.width * frame.contents.height)))
    data = np.frombuffer(
        array_pointer.contents, dtype=np.dtype(np.uint16)
    ).reshape(
        frame.contents.height, frame.contents.width
    )
    
    if frame.contents.data_bytes != (2 * frame.contents.width * frame.contents.height):
        return
    
    if not q.full():
        q.put(data)

PTR_PY_FRAME_CALLBACK = CFUNCTYPE(None, POINTER(uvc_frame), c_void_p)(py_frame_callback)


class ThermalCameraPublisher(Node):
    """ROS2 node for publishing thermal camera data"""
    
    def __init__(self, fps=None, interval=None, record_bag=False, bag_name='thermal_bag'):
        super().__init__('thermal_camera_publisher')
        
        # Create publisher
        self.publisher_ = self.create_publisher(Image, '/thermal/image_raw', 10)
        
        # Determine time interval
        if fps is not None:
            self.time_interval = 1.0 / fps
            self.get_logger().info(f'Publishing at {fps} FPS (interval: {self.time_interval:.3f}s)')
        elif interval is not None:
            self.time_interval = interval
            self.get_logger().info(f'Publishing every {self.time_interval:.3f} seconds')
        else:
            self.time_interval = 0.1  # Default: 10 FPS
            self.get_logger().info(f'Using default interval: {self.time_interval:.3f} seconds')
        
        # Recording setup
        self.record_bag = record_bag
        self.bag_writer = None
        
        if self.record_bag:
            self.setup_bag_writer(bag_name)
        
        # Frame counting
        self.frame_count = 0
        self.start_time = None
        
        # Camera dimensions (will be set after first frame)
        self.width = None
        self.height = None
            
    def setup_bag_writer(self, bag_name):
        """Setup rosbag2 writer"""
        self.bag_writer = rosbag2_py.SequentialWriter()
        
        storage_options = rosbag2_py.StorageOptions(
            uri=bag_name,
            storage_id='sqlite3')
        
        converter_options = rosbag2_py.ConverterOptions(
            input_serialization_format='cdr',
            output_serialization_format='cdr')
        
        self.bag_writer.open(storage_options, converter_options)
        
        # Create topic metadata with id parameter (required in ROS 2 Rolling)
        topic_info = rosbag2_py.TopicMetadata(
            id=0,
            name='/thermal/image_raw',
            type='sensor_msgs/msg/Image',
            serialization_format='cdr')
        
        self.bag_writer.create_topic(topic_info)
        self.get_logger().info(f'Recording to rosbag: {bag_name}')

        self.get_logger().info(f'Recording to rosbag: {bag_name}')
    
    def publish_frame(self, data):
        """Publish thermal frame as ROS2 Image message"""
        
        # Set dimensions on first frame
        if self.width is None:
            self.height, self.width = data.shape
            self.get_logger().info(f'Image size: {self.width}x{self.height}')
        
        # Create Image message
        msg = Image()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'thermal_camera'
        
        # Image properties
        msg.height = self.height
        msg.width = self.width
        msg.encoding = 'mono16'  # 16-bit grayscale
        msg.is_bigendian = 0
        msg.step = self.width * 2  # 2 bytes per pixel
        
        # Convert numpy array to bytes
        msg.data = data.tobytes()
        
        # Publish
        self.publisher_.publish(msg)
        
        # Write to bag if recording
        if self.bag_writer is not None:
            self.bag_writer.write(
                '/thermal/image_raw',
                serialize_message(msg),
                self.get_clock().now().nanoseconds)
        
        self.frame_count += 1
        
        # Log statistics
        if self.frame_count % 10 == 0:
            elapsed = (self.get_clock().now().nanoseconds - self.start_time) / 1e9
            actual_fps = self.frame_count / elapsed if elapsed > 0 else 0
            self.get_logger().info(
                f'Frame #{self.frame_count} | '
                f'Min: {np.min(data)} | Max: {np.max(data)} | '
                f'Mean: {np.mean(data):.1f} | '
                f'FPS: {actual_fps:.2f}')
    
    def cleanup(self):
        """Cleanup resources"""
        if self.bag_writer is not None:
            del self.bag_writer
            self.get_logger().info('Rosbag closed')


def main(args=None):
    parser = argparse.ArgumentParser(description='ROS2 thermal camera publisher node')
    parser.add_argument('--fps', type=float, default=None, help='Frames per second')
    parser.add_argument('--interval', type=float, default=None, help='Time interval in seconds')
    parser.add_argument('--record', action='store_true', help='Record to rosbag')
    parser.add_argument('--bag_name', type=str, default='thermal_bag', help='Rosbag name')
    
    parsed_args, unknown = parser.parse_known_args()
    
    # Initialize ROS2
    rclpy.init(args=args)
    
    # Create node
    node = ThermalCameraPublisher(
        fps=parsed_args.fps,
        interval=parsed_args.interval,
        record_bag=parsed_args.record,
        bag_name=parsed_args.bag_name
    )
    
    # Initialize UVC context
    ctx = POINTER(uvc_context)()
    dev = POINTER(uvc_device)()
    devh = POINTER(uvc_device_handle)()
    ctrl = uvc_stream_ctrl()
    
    res = libuvc.uvc_init(byref(ctx), 0)
    if res < 0:
        node.get_logger().error("uvc_init error")
        return
    
    try:
        res = libuvc.uvc_find_device(ctx, byref(dev), PT_USB_VID, PT_USB_PID, 0)
        if res < 0:
            node.get_logger().error("uvc_find_device error")
            return
        
        try:
            res = libuvc.uvc_open(dev, byref(devh))
            if res < 0:
                node.get_logger().error("uvc_open error - check permissions")
                return
            
            node.get_logger().info("Thermal camera opened!")
            print_device_info(devh)
            
            # Get Y16 format (raw 16-bit thermal data)
            frame_formats = uvc_get_frame_formats_by_guid(devh, VS_FMT_GUID_Y16)
            if len(frame_formats) == 0:
                node.get_logger().error("Device does not support Y16 format")
                return
            
            # Configure stream
            libuvc.uvc_get_stream_ctrl_format_size(
                devh, byref(ctrl), UVC_FRAME_FORMAT_Y16,
                frame_formats[0].wWidth, frame_formats[0].wHeight,
                int(1e7 / frame_formats[0].dwDefaultFrameInterval)
            )
            
            # Start streaming
            res = libuvc.uvc_start_streaming(devh, byref(ctrl), PTR_PY_FRAME_CALLBACK, None, 0)
            if res < 0:
                node.get_logger().error(f"uvc_start_streaming failed: {res}")
                return
            
            node.get_logger().info("Streaming started. Press Ctrl+C to stop.")
            
            node.start_time = node.get_clock().now().nanoseconds
            last_capture_time = time.time()
            
            try:
                while rclpy.ok():
                    current_time = time.time()
                    elapsed = current_time - last_capture_time
                    
                    # Check if it's time to capture
                    if elapsed >= node.time_interval:
                        try:
                            # Get data from queue
                            data = q.get(True, 0.1)
                            if data is not None:
                                node.publish_frame(data)
                                last_capture_time = current_time
                        except:
                            pass
                    
                    # Spin to process ROS callbacks
                    rclpy.spin_once(node, timeout_sec=0.001)
            
            except KeyboardInterrupt:
                node.get_logger().info(f"Interrupted by user. Captured {node.frame_count} frames.")
            
            finally:
                libuvc.uvc_stop_streaming(devh)
                node.get_logger().info("Streaming stopped.")
        
        finally:
            libuvc.uvc_unref_device(dev)
    
    finally:
        libuvc.uvc_exit(ctx)
        node.cleanup()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
