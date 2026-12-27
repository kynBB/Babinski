using System;
using UnityEngine;

namespace Babinski.Unity.Editor
{
    /// <summary>
    /// 検証 CLI 撮影用に、全 Babinski ランタイムコンポーネント（Runner=200 / StrandExpand=220 /
    /// HairTie=228 / HairRenderer=230 / Visualizer=250）の LateUpdate 完了直後に同期コールバックを発火するフック。
    /// -batchmode で GameView の自動カメラ描画が走らない環境でも、同一フレームの動的描画キュー
    /// （Graphics.RenderPrimitives / RenderMesh / DrawMesh）が生きた状態で Camera.Render() を実行する。
    /// </summary>
    [DefaultExecutionOrder(1000)]
    public sealed class BabinskiCliCaptureHook : MonoBehaviour
    {
        public Action OnLateUpdateCallback;

        private void LateUpdate()
        {
            OnLateUpdateCallback?.Invoke();
        }

        private void OnDestroy()
        {
            OnLateUpdateCallback = null;
        }
    }
}
