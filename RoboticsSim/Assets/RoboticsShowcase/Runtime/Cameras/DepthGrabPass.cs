using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.HighDefinition;

namespace RoboticsShowcase.Cameras
{
    /// Copies HDRP's depth buffer, as metres along the camera's axis, into a texture we own.
    class DepthGrabPass : CustomPass
    {
        public RenderTexture target;
        public Material material;

        protected override void Execute(CustomPassContext ctx)
        {
            if (target == null || material == null) return;
            CoreUtils.SetRenderTarget(ctx.cmd, target, ClearFlag.None);
            CoreUtils.DrawFullScreen(ctx.cmd, material, ctx.propertyBlock, 0);
        }
    }
}
