import rclpy
from rclpy.node import Node
from rclpy.serialization import serialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
import time
import sys

class AllTopicsRecorder(Node):
    def __init__(self, bag_name='all_topics_bag', exclude_topics=None):
        super().__init__('all_topics_recorder')
        
        if exclude_topics is None:
            exclude_topics = ['/parameter_events', '/rosout']
        
        # Set up rosbag writer
        self.writer = rosbag2_py.SequentialWriter()
        storage_options = rosbag2_py.StorageOptions(
            uri=bag_name,
            storage_id='sqlite3'
        )
        converter_options = rosbag2_py.ConverterOptions('', '')
        self.writer.open(storage_options, converter_options)
        
        # Wait for topic discovery
        self.get_logger().info('Waiting for topic discovery...')
        time.sleep(2)
        
        # Get all available topics
        topic_names_and_types = self.get_topic_names_and_types()
        
        # Filter out unwanted topics
        filtered_topics = [
            (name, types) for name, types in topic_names_and_types
            if name not in exclude_topics
        ]
        
        self.get_logger().info(f'Found {len(filtered_topics)} topics to record:')
        
        # Create subscriptions for all topics
        self._subs = []
        self.message_counts = {}
        topic_id = 0  # Initialize topic ID counter
        
        for topic_name, topic_types in filtered_topics:
            # Use the first type if multiple types exist
            topic_type = topic_types[0]
            
            self.get_logger().info(f'  - {topic_name} [{topic_type}]')
            
            # Create topic metadata with ID
            topic_info = rosbag2_py.TopicMetadata(
                id=topic_id,
                name=topic_name,
                type=topic_type,
                serialization_format='cdr'
            )
            self.writer.create_topic(topic_info)
            topic_id += 1  # Increment for next topic
            
            # Get message class dynamically
            try:
                msg_class = get_message(topic_type)
                
                # Initialize message counter
                self.message_counts[topic_name] = 0
                
                # Create subscription
                sub = self.create_subscription(
                    msg_class,
                    topic_name,
                    lambda msg, name=topic_name: self.topic_callback(msg, name),
                    10
                )
                self._subs.append(sub)
                
            except Exception as e:
                self.get_logger().error(f'Failed to subscribe to {topic_name}: {e}')
        
        self.get_logger().info(f'\nRecording {len(self._subs)} topics. Press Ctrl+C to stop.\n')
        
        # Create timer to print statistics
        self.create_timer(5.0, self.print_statistics)
    
    def topic_callback(self, msg, topic_name):
        """Callback to write message to bag"""
        try:
            self.writer.write(
                topic_name,
                serialize_message(msg),
                self.get_clock().now().nanoseconds
            )
            self.message_counts[topic_name] += 1
        except Exception as e:
            self.get_logger().error(f'Error writing message from {topic_name}: {e}')
    
    def print_statistics(self):
        """Print recording statistics"""
        total_messages = sum(self.message_counts.values())
        self.get_logger().info(f'Total messages recorded: {total_messages}')
        for topic, count in sorted(self.message_counts.items()):
            if count > 0:
                self.get_logger().info(f'  {topic}: {count}')
    
    def __del__(self):
        """Cleanup when node is destroyed"""
        if hasattr(self, 'writer'):
            self.get_logger().info('Closing bag file...')
            del self.writer

def main(args=None):
    rclpy.init(args=args)
    
    # Parse command line arguments for bag name
    bag_name = 'recorded_bag'
    if len(sys.argv) > 1:
        bag_name = sys.argv[1]
    
    recorder = AllTopicsRecorder(bag_name=bag_name)
    
    try:
        rclpy.spin(recorder)
    except KeyboardInterrupt:
        recorder.get_logger().info('\nRecording stopped by user')
        recorder.print_statistics()
    finally:
        recorder.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
