namespace QuestNav.UI
{
    /// <summary>Summarizes local tracked Unity frames between headset display updates.</summary>
    public class HeadsetStatus
    {
        private int lastFrame = -1;
        private int trackedFrames;
        private double? lastRefresh;

        public void RecordTrackedFrame(int frame)
        {
            if (frame != lastFrame)
            {
                lastFrame = frame;
                trackedFrames++;
            }
        }

        public string Refresh(
            double now,
            bool tracking,
            int losses,
            int batteryPercent,
            bool charging
        )
        {
            string state = tracking ? "Tracking" : "Finding position";
            if (!tracking && losses > 0)
                state = "Tracking lost";
            string rate = "—";
            if (tracking && lastRefresh.HasValue && now > lastRefresh.Value)
            {
                double hz = trackedFrames / (now - lastRefresh.Value);
                rate = $"{hz:0.0} Hz";
                if (hz < 50)
                    rate = $"<color=#FFD166>{rate}</color>";
            }

            lastRefresh = tracking ? now : (double?)null;
            trackedFrames = 0;
            string battery = batteryPercent >= 0 ? $"{batteryPercent}%" : "unavailable";
            if (charging)
                battery += " (charging)";
            return $"QuestNav mode  |  {state}\n<size=80%>Local pose {rate}  |  Battery {battery}</size>";
        }
    }
}
