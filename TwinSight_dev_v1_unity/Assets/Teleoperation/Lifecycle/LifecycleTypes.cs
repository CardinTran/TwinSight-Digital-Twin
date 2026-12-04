using System;
using UnityEngine;

namespace TwinSight.Teleoperation
{
    [Serializable] public class LifecycleCapabilities
    {
        public bool pwm_outputs, atomic_output_enable, servo_power_switch, voltage_monitor, current_monitor, measured_position, simulation;
    }
    [Serializable] public class LifecyclePower
    {
        // Nullable JSON values are ignored unless their availability flag is true.
        public bool supply_enabled, supply_known, voltage_available, current_available, holding_possible;
        public double voltage_v, current_a;
    }
    [Serializable] public class LifecycleSnapshot
    {
        public int schema_version=1, operation_id;
        public string state="UNKNOWN",mode="unknown",operation="",position_source="unknown",fault="",fault_code="",fault_reason="";
        public string fault_reset_block;
        public float progress;
        public bool command_complete, physical_arrival_verified, support_confirmed, position_valid, measured_available;
        public bool outputs_enabled, outputs_known, servo_power_known, servo_power_on, simulated, motion_enabled;
        public string[] allowed_actions=Array.Empty<string>(),joint_names=Array.Empty<string>();
        public double[] requested=Array.Empty<double>(),commanded=Array.Empty<double>(),estimated=Array.Empty<double>(),measured=Array.Empty<double>();
        public bool requested_valid,commanded_valid,estimated_valid;
        public double stamp_sec,age_sec;
        public LifecycleCapabilities capabilities=new LifecycleCapabilities();
        public LifecyclePower power=new LifecyclePower();
        public string[] torque_warnings=Array.Empty<string>();
        public bool Can(string action) => allowed_actions!=null && Array.IndexOf(allowed_actions,Canonical(action))>=0;
        public static string Canonical(string action) => action=="reset"?"reset_fault":action;
        public static LifecycleSnapshot Unsupported() => new LifecycleSnapshot {fault_reason="Lifecycle status unavailable; initialization authority is required"};
    }
    [Serializable] public class LifecycleProfiles
    {
        public double[] PARK, HOME, TEST;
    }
    [Serializable] public class LifecyclePowerRequirements
    {
        public bool require_voltage,require_current;
        public double voltage_min_v,current_max_a;
    }
    [Serializable] public class LifecycleConfiguration
    {
        public int schema_version=1;
        public string model_id,units,notes;
        public bool simulation_only,physically_verified,hardware_commissioned,activation_validated;
        public string[] joint_names;
        public LifecycleProfiles profiles;
        public double[] max_velocity_rad_s,max_acceleration_rad_s2;
        public double min_trajectory_duration_sec=1,trajectory_timeout_scale=2,command_timeout_sec=.5,feedback_timeout_sec=.5;
        public LifecyclePowerRequirements power=new LifecyclePowerRequirements();
        public static LifecycleConfiguration Parse(string json)
        {
            if(string.IsNullOrWhiteSpace(json)) throw new ArgumentException("Lifecycle configuration file is missing");
            return JsonUtility.FromJson<LifecycleConfiguration>(json);
        }
        public void Validate(RobotConfiguration robot,bool simulation)
        {
            robot.Validate();
            if(schema_version!=1 || model_id!="TwinSightRoboticArm-CAD-v1" || units!="rad" || profiles==null || joint_names==null ||
                joint_names.Length!=robot.names.Length) throw new ArgumentException("Lifecycle schema, model, units or joint names are invalid");
            for(int i=0;i<robot.names.Length;i++) if(joint_names[i]!=robot.names[i])throw new ArgumentException("Lifecycle joint order/model mismatch");
            if(!robot.ValidJoints(profiles.PARK)||!robot.ValidJoints(profiles.HOME)||!robot.ValidJoints(profiles.TEST))
                throw new ArgumentException("PARK/HOME/TEST must contain every named joint inside configured limits");
            if(max_velocity_rad_s==null || max_acceleration_rad_s2==null || max_velocity_rad_s.Length!=robot.names.Length || max_acceleration_rad_s2.Length!=robot.names.Length)
                throw new ArgumentException("Lifecycle trajectory limits must cover all joints");
            for(int i=0;i<robot.names.Length;i++)
                if(!RobotConfiguration.Finite(max_velocity_rad_s[i]) || max_velocity_rad_s[i]<=0 || max_velocity_rad_s[i]>robot.maxVelocity[i]+1e-6 ||
                    !RobotConfiguration.Finite(max_acceleration_rad_s2[i]) || max_acceleration_rad_s2[i]<=0 || max_acceleration_rad_s2[i]>robot.maxAcceleration[i]+1e-6)
                    throw new ArgumentException("Lifecycle trajectory rates exceed the selected model's configured bounds");
            foreach(double value in new[]{min_trajectory_duration_sec,trajectory_timeout_scale,command_timeout_sec,feedback_timeout_sec})
                if(!RobotConfiguration.Finite(value)||value<=0)throw new ArgumentException("Lifecycle timing must be positive and finite");
            if(trajectory_timeout_scale<1)throw new ArgumentException("Trajectory timeout scale must be at least one");
            if(!simulation && (simulation_only||!physically_verified||!hardware_commissioned||!activation_validated))
                throw new ArgumentException("Physical calibration, named poses and supported activation are not commissioned");
        }
    }

    // Analytic coordinated quintic: zero endpoint speed/acceleration, one shared duration.
    public sealed class LifecycleTrajectory
    {
        readonly double[] start,target;
        public double Duration {get;}
        public LifecycleTrajectory(double[] from,double[] to,double[] velocity,double[] acceleration,double minimumDuration)
        {
            if(from==null||to==null||velocity==null||acceleration==null||from.Length==0||to.Length!=from.Length||velocity.Length!=from.Length||acceleration.Length!=from.Length)
                throw new ArgumentException("Trajectory arrays must match");
            start=(double[])from.Clone();target=(double[])to.Clone();double duration=minimumDuration;
            if(!RobotConfiguration.Finite(duration)||duration<=0)throw new ArgumentException("Invalid trajectory duration");
            for(int i=0;i<from.Length;i++)
            {
                if(!RobotConfiguration.Finite(from[i])||!RobotConfiguration.Finite(to[i])||!RobotConfiguration.Finite(velocity[i])||!RobotConfiguration.Finite(acceleration[i])||velocity[i]<=0||acceleration[i]<=0)
                    throw new ArgumentException("Invalid trajectory values");
                double distance=Math.Abs(to[i]-from[i]);
                duration=Math.Max(duration,Math.Max(1.875*distance/velocity[i],Math.Sqrt(5.773502691896258*distance/acceleration[i])));
            }
            Duration=duration;
        }
        public double[] Sample(double elapsed)
        {
            if(!RobotConfiguration.Finite(elapsed))throw new ArgumentException("Invalid trajectory time");
            double s=Math.Max(0,Math.Min(1,elapsed/Duration));double blend=s*s*s*(10+s*(-15+6*s));
            var result=new double[start.Length];for(int i=0;i<result.Length;i++)result[i]=start[i]+(target[i]-start[i])*blend;return result;
        }
    }
}
