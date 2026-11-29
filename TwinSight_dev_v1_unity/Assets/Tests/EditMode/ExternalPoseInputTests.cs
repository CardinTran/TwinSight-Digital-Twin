using NUnit.Framework;
using UnityEngine;
using TwinSight.Teleoperation;

public class ExternalPoseInputTests
{
    [Test] public void ProviderMustSupplyFreshTrackingAndActionsAreConsumedOnce()
    {
        var item=new GameObject("Temporary external input test");
        try
        {
            var input=item.AddComponent<ExternalPoseInput>();
            Assert.IsFalse(input.Read().rightTracked);
            input.Submit(new TeleopInputFrame {headTracked=true,rightTracked=true,enable=true,
                rightPose=new Pose(Vector3.zero,Quaternion.identity)});
            Assert.IsTrue(input.Read().enable);
            var next=input.Read();Assert.IsFalse(next.enable);Assert.IsTrue(next.rightTracked);
        }
        finally { Object.DestroyImmediate(item); }
    }
    [Test] public void InvalidTrackingTimeoutFailsClosed()
    {
        var item=new GameObject("Temporary external input timeout test");
        try
        {
            var input=item.AddComponent<ExternalPoseInput>();
            input.Submit(new TeleopInputFrame {rightTracked=true});
            input.trackingTimeout=float.NaN;Assert.IsFalse(input.Read().rightTracked);
            input.trackingTimeout=-1;Assert.IsFalse(input.Read().rightTracked);
        }
        finally { Object.DestroyImmediate(item); }
    }
}
