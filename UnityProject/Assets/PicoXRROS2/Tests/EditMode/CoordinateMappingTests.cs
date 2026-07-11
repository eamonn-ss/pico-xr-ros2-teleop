#if UNITY_EDITOR
using NUnit.Framework;
using UnityEngine;

public class CoordinateMappingTests
{
    [Test]
    public void DocumentedAxisMapping_IsRightHanded()
    {
        Vector3 robotX = new Vector3(0f, 0f, 1f);   // Unity forward
        Vector3 robotY = new Vector3(-1f, 0f, 0f);  // Unity left
        Vector3 robotZ = new Vector3(0f, 1f, 0f);   // Unity up
        Assert.That(Vector3.Dot(Vector3.Cross(robotX, robotY), robotZ), Is.GreaterThan(0.999f));
    }
}
#endif
