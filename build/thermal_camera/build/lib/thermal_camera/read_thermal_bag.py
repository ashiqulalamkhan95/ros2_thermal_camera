#!/usr/bin/env python3
import os
import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py

def read_thermal_bag(bag_path, output_dir='thermal_images'):
    """Read thermal images from ROS2 bag and save as images"""
    
    # Create output directory
    os.makedirs(output_dir, exist_ok=True)
    
    # Open the bag
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr')
    reader.open(storage_options, converter_options)
    
    # Get topic types
    topic_types = reader.get_all_topics_and_types()
    
    def get_type(topic_name):
        for topic_type in topic_types:
            if topic_type.name == topic_name:
                return topic_type.type
        return None
    
    # Read messages
    frame_count = 0
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        
        if topic == '/thermal/image_raw':
            # Deserialize the message
            msg_type = get_message(get_type(topic))
            msg = deserialize_message(data, msg_type)
            
            # Convert to numpy array
            # Image is mono16 (16-bit grayscale)
            img_array = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
            
            # Save as 16-bit PNG (preserves thermal data)
            output_path = os.path.join(output_dir, f'thermal_frame_{frame_count:06d}.png')
            cv2.imwrite(output_path, img_array)
            
            # Also save normalized 8-bit version for easy viewing
            img_normalized = cv2.normalize(img_array, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
            output_path_8bit = os.path.join(output_dir, f'thermal_frame_{frame_count:06d}_8bit.png')
            cv2.imwrite(output_path_8bit, img_normalized)
            
            print(f"Saved frame {frame_count} | Min: {img_array.min()} | Max: {img_array.max()} | Timestamp: {timestamp}")
            frame_count += 1
    
    print(f"\nExtracted {frame_count} frames to {output_dir}/")
    del reader

if __name__ == '__main__':
    import sys
    
    bag_path = sys.argv[1] if len(sys.argv) > 1 else 'thermal_bag'
    output_dir = sys.argv[2] if len(sys.argv) > 2 else 'thermal_images'
    
    print(f"Reading bag: {bag_path}")
    print(f"Output directory: {output_dir}")
    
    read_thermal_bag(bag_path, output_dir)
