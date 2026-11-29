using System;
using RosMessageTypes.Sensor;
using RosMessageTypes.Geometry;
using RosMessageTypes.BuiltinInterfaces;

namespace TwinSight.Teleoperation
{
    // Message construction can be verified without a ROS graph or a socket.
    public static class RosCommandMessages
    {
        public static JointStateMsg Joints(RobotConfiguration config,RobotCommand command)
        {
            if(command==null || !config.ValidJoints(command.joints)) throw new ArgumentException("Invalid joint command");
            var message=new JointStateMsg {name=(string[])config.names.Clone(),position=(double[])command.joints.Clone()};
            Stamp(message.header.stamp,command.utcStamp); return message;
        }
        public static TwistStampedMsg Base(RobotConfiguration config,RobotCommand command)
        {
            if(command==null || !config.ValidBase(command.baseVelocity)) throw new ArgumentException("Invalid base command");
            var message=new TwistStampedMsg(); Stamp(message.header.stamp,command.utcStamp);
            message.header.frame_id="base_link";
            message.twist.linear.x=command.baseVelocity.x;message.twist.linear.y=command.baseVelocity.y;
            message.twist.angular.z=command.baseVelocity.z;return message;
        }
        public static void Stamp(TimeMsg stamp,double seconds)
        {
            if(!RobotConfiguration.Finite(seconds)||seconds<=0||seconds>=int.MaxValue) throw new ArgumentException("Invalid ROS timestamp");
#if ROS2
            stamp.sec=(int)Math.Floor(seconds);
#else
            stamp.sec=(uint)Math.Floor(seconds);
#endif
            stamp.nanosec=(uint)((seconds-Math.Floor(seconds))*1e9);
        }
    }
}
