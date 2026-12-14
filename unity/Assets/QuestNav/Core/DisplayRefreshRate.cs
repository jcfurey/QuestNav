using System;

namespace QuestNav.Core
{
    /// <summary>Negotiate the pose frame rate once per focused XR session.</summary>
    public sealed class DisplayRefreshRate
    {
        private const float Target = QuestNavConstants.Display.DISPLAY_FREQUENCY;
        private const int MaxRequests = 3;
        private int requests;
        private double nextCheck;

        public void Reset()
        {
            requests = 0;
            nextCheck = 0;
        }

        // A permission dialog, sleep or the system menu can replace the active XR session.
        public bool ShouldCheck(double now, bool focused, bool powerSaving)
        {
            if (!focused || powerSaving)
            {
                Reset();
                return false;
            }
            return now >= nextCheck;
        }

        // The SDK setter is asynchronous and does not report whether the change took effect.
        // Only a subsequent read can confirm it. Leave unsupported and throttled modes alone.
        public float? Request(double now, float current, float[] supported)
        {
            if (Math.Abs(current - Target) < 0.1f || requests >= MaxRequests)
            {
                nextCheck = double.PositiveInfinity;
                return null;
            }

            nextCheck = now + 1;
            if (current <= 0 || supported == null || supported.Length == 0)
                return null;
            foreach (float rate in supported)
            {
                if (Math.Abs(rate - Target) < 0.1f)
                {
                    requests++;
                    return rate;
                }
            }
            nextCheck = double.PositiveInfinity;
            return null;
        }
    }
}
