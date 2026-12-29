using System;
using UnityEngine;

namespace Babinski.Unity.Harness
{
    /// <summary>
    /// 検証 CLI 撮影用に、全 Babinski ランタイムコンポーネント（Runner=200 / StrandExpand=220 /
    /// HairTie=228 / HairRenderer=230 / Visualizer=250）の LateUpdate 完了直後に同期コールバックを発火するフック。
    /// -batchmode で GameView の自動カメラ描画が走らない環境でも、同一フレームの動的描画キュー
    /// （Graphics.RenderPrimitives / RenderMesh / DrawMesh）が生きた状態で Camera.Render() を実行する。
    /// ランタイムアセンブリ（Babinski.Unity）に配置することで Play Mode 中の AddComponent を成立させ、
    /// 単一コールバック所有・再入防止・例外時ワンショット解除により毎フレーム再発を防ぐ。
    /// </summary>
    [DefaultExecutionOrder(1000)]
    public sealed class BabinskiCliCaptureHook : MonoBehaviour
    {
        private Action _callback;
        private bool _isInvoking;

        public void SetCallback(Action callback)
        {
            _callback = callback;
        }

        public void ClearCallback()
        {
            _callback = null;
        }

        private void LateUpdate()
        {
            if (_isInvoking || _callback == null)
            {
                return;
            }

            Action cb = _callback;
            _isInvoking = true;
            try
            {
                cb.Invoke();
            }
            catch (Exception ex)
            {
                // 未捕捉例外が次フレーム以降も毎フレーム再発するのを防ぐためコールバックを解除して記録する
                _callback = null;
                Debug.LogException(ex, this);
            }
            finally
            {
                _isInvoking = false;
            }
        }

        private void OnDestroy()
        {
            _callback = null;
            _isInvoking = false;
        }
    }
}
