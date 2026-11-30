using System;
using UnityEditor;
using UnityEngine;
using TwinSight.Teleoperation;

// Read-only validation: no scene mutation, network connection or physical output.
public static class LifecycleChecks
{
    [MenuItem("TwinSight/Validate lifecycle simulation profile")]
    public static void Run()
    {
        var text=Resources.Load<TextAsset>("arm_lifecycle.simulation");
        if(!text)throw new InvalidOperationException("Missing Resources/arm_lifecycle.simulation.json");
        var model=new RobotConfiguration();
        var profile=LifecycleConfiguration.Parse(text.text);profile.Validate(model,true);
        var backend=new RobotLifecycleBackend(model,profile);backend.Tick(0,0);
        if(backend.Status.state!="UNKNOWN"||backend.Feedback.enabled||backend.Request("enable"))
            throw new InvalidOperationException("Lifecycle startup lockout failed");
        if(!backend.Request("confirm_parked",true)||!backend.Request("initialize"))
            throw new InvalidOperationException("Supported simulation initialization rejected");
        double clock=0;
        while(clock<10&&backend.Status.state!="READY"&&backend.Status.state!="FAULT")
        {clock+=.01;backend.Tick(clock,.01f);}
        if(backend.Status.state!="READY"||backend.Feedback.enabled||backend.Status.measured_available)
            throw new InvalidOperationException("Simulation initialization failed: "+backend.Status.state+" / "+backend.Status.fault_reason);
        if(!backend.Request("park"))throw new InvalidOperationException("Parking request rejected");
        double end=clock+10;
        while(clock<end&&!backend.Status.command_complete&&backend.Status.state!="FAULT")
        {clock+=.01;backend.Tick(clock,.01f);}
        if(backend.Status.state!="PARKING"||backend.Status.support_confirmed||!backend.Status.command_complete)
            throw new InvalidOperationException("Parking support gate failed");
        if(!backend.Request("confirm_support",true)||!backend.Request("shutdown"))
            throw new InvalidOperationException("Supported shutdown rejected");
        clock+=.01;backend.Tick(clock,.01f);
        if(backend.Status.state!="PARKED"||backend.Status.outputs_enabled||backend.Status.servo_power_known)
            throw new InvalidOperationException("Shutdown confused PWM outputs with supply switching");
        Debug.Log("LifecycleChecks: PASS — illustrative simulation profile, supported startup/home/park/shutdown; physical calibration unverified.");
    }
}
