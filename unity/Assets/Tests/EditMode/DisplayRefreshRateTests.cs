using System;
using NUnit.Framework;
using QuestNav.Core;

namespace QuestNav.Tests
{
    public class DisplayRefreshRateTests
    {
        private static readonly float[] QuestRates = { 72, 80, 90, 120.00001f };

        [Test]
        public void WaitsForFocusAndConfirmsTheChangeOnALaterFrame()
        {
            var rate = new DisplayRefreshRate();
            Assert.IsFalse(rate.ShouldCheck(0, false, false));
            Assert.IsTrue(rate.ShouldCheck(1, true, false));
            Assert.AreEqual(QuestRates[3], rate.Request(1, 72, QuestRates));
            Assert.IsFalse(rate.ShouldCheck(1.5, true, false));
            Assert.IsTrue(rate.ShouldCheck(2, true, false));
            Assert.IsNull(rate.Request(2, 120, QuestRates));
            Assert.IsFalse(rate.ShouldCheck(10, true, false));

            // A new focused session can start back at 72 Hz.
            Assert.IsFalse(rate.ShouldCheck(11, false, false));
            Assert.IsTrue(rate.ShouldCheck(12, true, false));
            Assert.AreEqual(QuestRates[3], rate.Request(12, 72, QuestRates));
        }

        [Test]
        public void DoesNotOverridePowerSavingOrRequestAnUnsupportedRate()
        {
            var rate = new DisplayRefreshRate();
            Assert.IsFalse(rate.ShouldCheck(0, true, true));
            Assert.IsTrue(rate.ShouldCheck(1, true, false));
            Assert.IsNull(rate.Request(1, 72, new float[] { 72, 90 }));
            Assert.IsFalse(rate.ShouldCheck(3, true, false));
            rate.Reset();
            Assert.IsTrue(rate.ShouldCheck(4, true, false));
            Assert.IsNull(rate.Request(4, 120.00001f, QuestRates));
        }

        [Test]
        public void RetriesUnavailableReadingsAndBoundsRejectedRequests()
        {
            var rate = new DisplayRefreshRate();
            Assert.IsNull(rate.Request(0, 0, QuestRates));
            Assert.IsNull(rate.Request(1, 72, Array.Empty<float>()));
            for (int t = 2; t < 5; ++t)
            {
                Assert.IsTrue(rate.ShouldCheck(t, true, false));
                Assert.AreEqual(QuestRates[3], rate.Request(t, 72, QuestRates));
            }
            Assert.IsTrue(rate.ShouldCheck(5, true, false));
            Assert.IsNull(rate.Request(5, 72, QuestRates));
            Assert.IsFalse(rate.ShouldCheck(60, true, false));
            rate.Reset();
            Assert.IsTrue(rate.ShouldCheck(61, true, false));
            Assert.AreEqual(QuestRates[3], rate.Request(61, 72, QuestRates));
        }
    }
}
