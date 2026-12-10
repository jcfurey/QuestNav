using NUnit.Framework;
using QuestNav.UI;

namespace QuestNav.Tests
{
    public class HeadsetStatusTests
    {
        [Test]
        public void MeasuresDistinctTrackedFramesOverWallTime()
        {
            var status = new HeadsetStatus();
            status.Refresh(0, true, 0, 75, false);
            for (int frame = 1; frame <= 30; frame++)
            {
                status.RecordTrackedFrame(frame);
                status.RecordTrackedFrame(frame);
            }

            string text = status.Refresh(0.5, true, 0, 75, true);
            StringAssert.Contains($"Local pose {60:0.0} Hz", text);
            StringAssert.Contains("Battery 75% (charging)", text);
            status.RecordTrackedFrame(30);
            string stalled = status.Refresh(1, true, 0, 75, false);
            StringAssert.Contains($"<color=#FFD166>{0:0.0} Hz</color>", stalled);
        }

        [Test]
        public void ReacquiringTrackingStartsANewMeasurement()
        {
            var status = new HeadsetStatus();
            string initial = status.Refresh(0, false, 0, -100, false);
            StringAssert.Contains("QuestNav mode  |  Finding position", initial);
            StringAssert.Contains("Battery unavailable", initial);
            status.Refresh(1, true, 0, 75, false);
            status.RecordTrackedFrame(12);
            StringAssert.Contains("Tracking lost", status.Refresh(2, false, 1, 75, false));
            string recovered = status.Refresh(20, true, 1, 75, false);
            StringAssert.Contains("QuestNav mode  |  Tracking", recovered);
            StringAssert.Contains("Local pose —", recovered);
        }
    }
}
