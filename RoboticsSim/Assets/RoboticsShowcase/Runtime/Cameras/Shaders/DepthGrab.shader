Shader "Hidden/RoboticsShowcase/DepthGrab"
{
    HLSLINCLUDE
    #pragma vertex Vert
    #pragma target 4.5
    #include "Packages/com.unity.render-pipelines.high-definition/Runtime/RenderPipeline/RenderPass/CustomPass/CustomPassCommon.hlsl"

    float Frag(Varyings varyings) : SV_Target
    {
        float raw = LoadCameraDepth(varyings.positionCS.xy);
        if (raw == UNITY_RAW_FAR_CLIP_VALUE) return 0;          // sky: nothing there to measure
        return LinearEyeDepth(raw, _ZBufferParams);
    }
    ENDHLSL

    SubShader
    {
        Tags { "RenderPipeline" = "HDRenderPipeline" }
        Pass
        {
            ZWrite Off ZTest Always Blend Off Cull Off
            HLSLPROGRAM
            #pragma fragment Frag
            ENDHLSL
        }
    }
}
