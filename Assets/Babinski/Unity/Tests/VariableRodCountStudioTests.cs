using Babinski.Physics.Config;
using Babinski.Unity.Editor;
using Babinski.Unity.Harness;
using Babinski.Unity.UI;
using NUnit.Framework;
using UnityEngine;

namespace Babinski.Unity.Tests
{
    /// <summary>
    /// Issue #115: Studio ランタイムでの可変ガイドロッド本数切替・プリセット連携・リプレイ CLI 引数パースを検証する EditMode テスト。
    /// </summary>
    public sealed class VariableRodCountStudioTests
    {
        [Test]
        public void PonytailSimulationRunner_RodCountSetter_UpdatesSolverTopologyAndScaledParameters()
        {
            GameObject go = new GameObject("VariableRodCountRunnerTest");
            try
            {
                PonytailSimulationRunner runner = go.AddComponent<PonytailSimulationRunner>();
                runner.ResetSimulation();
                Assert.AreEqual(16, runner.Solver.Profile.RodCount);

                runner.RodCount = 32;
                Assert.AreEqual(32, runner.RodCount);
                Assert.AreEqual(32, runner.Solver.Profile.RodCount);
                Assert.AreEqual(HairBundlePhysicsSpec.Default.TotalBendingStiffnessRoot / 32.0f, runner.Solver.Profile.BendingStiffnessRoot, 1e-6f);
                Assert.AreEqual(HairBundlePhysicsSpec.Default.BundleRootOrientationCompliance * 32.0f, runner.Solver.Config.RootOrientationCompliance, 1e-6f);

                StudioPreset preset64 = StudioPreset.Default;
                preset64.Physics.RodCount = 64;
                StudioPresetBridge.ApplyPreset(preset64, runner, null, null, null, null);
                Assert.AreEqual(64, runner.RodCount);
                Assert.AreEqual(64, runner.Solver.Profile.RodCount);

                StudioPreset captured = StudioPresetBridge.CaptureCurrentPreset("Cap64", runner, null, null, null, null);
                Assert.AreEqual(64, captured.Physics.RodCount);
            }
            finally
            {
                Object.DestroyImmediate(go);
            }
        }

        [Test]
        public void BabinskiTrajectoryReplayCli_ParseCommandLineArgs_ParsesExpectedFlags()
        {
            string[] args =
            {
                "-babinskiReplayCsv=path/to/ref583.csv",
                "-babinskiOutDir=out/dir",
                "-babinskiGifFileName=test.gif",
                "-babinskiRodCount=64",
                "-babinskiGifFps=30",
                "-babinskiSimHz=60",
                "-babinskiWidth=960",
                "-babinskiHeight=540",
                "-babinskiCameraMode=FrontThreeQuarter",
                "-babinskiRenderMode=WhiteLines",
                "-babinskiSaveFrames=false"
            };

            TrajectoryReplayOptions opts = BabinskiTrajectoryReplayCli.ParseCommandLineArgs(args);
            Assert.AreEqual("path/to/ref583.csv", opts.CsvPath);
            Assert.AreEqual("out/dir", opts.OutputDirectory);
            Assert.AreEqual("test.gif", opts.GifFileName);
            Assert.AreEqual(64, opts.RodCount);
            Assert.AreEqual(30, opts.GifFps);
            Assert.AreEqual(60, opts.SimHz);
            Assert.AreEqual(960, opts.Width);
            Assert.AreEqual(540, opts.Height);
            Assert.AreEqual(ReplayCameraMode.FrontThreeQuarter, opts.CameraMode);
            Assert.AreEqual(ReplayRenderMode.WhiteLines, opts.RenderMode);
            Assert.IsFalse(opts.SaveFrames);
        }
    }
}
