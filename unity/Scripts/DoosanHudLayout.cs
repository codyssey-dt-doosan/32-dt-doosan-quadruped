using UnityEngine;

/// <summary>Shared bottom dock for patrol and inspection information.</summary>
public static class DoosanHudLayout
{
    public static Matrix4x4 Begin(Camera inset, bool inspection, out Rect patrol, out Rect sensors)
    {
        const float margin = 12f;
        float left = margin;
        // Camera viewports use a bottom-left origin, so reserve the lower-left inset.
        if (inset && inset.isActiveAndEnabled && inset.rect.yMin < .35f && inset.rect.xMin < .4f)
            left = Mathf.Max(left, inset.rect.xMax * Screen.width + margin);

        float width = Mathf.Max(1f, Screen.width - left - margin);
        float height = inspection ? 128f : 36f;
        float scale = Mathf.Min(1f, width / 560f, Mathf.Max(1f, Screen.height - 2f * margin) / height);
        float top = Screen.height - margin - height * scale;
        patrol = new Rect(left, top, width / scale, 36f);
        sensors = new Rect(left, top + 40f, width / scale, 88f);
        var previous = GUI.matrix;
        GUIUtility.ScaleAroundPivot(new Vector2(scale, scale), new Vector2(left, top));
        return previous;
    }
}
