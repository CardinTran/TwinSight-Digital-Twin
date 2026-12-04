using System;

// Status liveness uses the local monotonic receive clock. Remote sequence only
// rejects replay; remote time is never compared with the Windows wall clock here.
public sealed class DesktopArmStatusTiming
{
    public string Epoch { get; private set; }
    long sequence;
    double sourceStamp, receivedAt = double.NegativeInfinity;

    public bool Accept(string epoch, long nextSequence, double stamp, double now)
    {
        if (string.IsNullOrEmpty(epoch) || nextSequence < 0 ||
            (nextSequence == 0 && !(stamp > 0 && stamp < int.MaxValue)))
            return false;
        if (epoch == Epoch &&
            (sequence > 0 ? nextSequence <= sequence : nextSequence == 0 && stamp <= sourceStamp))
            return false;
        Epoch = epoch;
        sequence = nextSequence;
        sourceStamp = stamp;
        receivedAt = now;
        return true;
    }

    public bool Fresh(bool link, double now) => link && now >= receivedAt && now - receivedAt < .6;

    // Keep ordering on transient loss so buffered duplicates cannot refresh liveness.
    public void Invalidate() => receivedAt = double.NegativeInfinity;

    public void Reset()
    {
        Epoch = null;
        sequence = 0;
        sourceStamp = 0;
        Invalidate();
    }
}

