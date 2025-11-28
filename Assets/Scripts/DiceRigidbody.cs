using UnityEngine;

public class DiceRigidbody : BaseRigidbody
{
    protected override Vector3[] LocalVertices => _localVertices;

    private float sideLength = 1.0f;
    
    protected override Matrix3x3 InertiaRefMatrix => new Matrix3x3(
        new Vector3(mass * (sideLength * sideLength + sideLength * sideLength)/12f, 0, 0),
        new Vector3(0, mass * (sideLength * sideLength + sideLength * sideLength)/ 12f, 0),
        new Vector3(0, 0, mass * (sideLength * sideLength + sideLength * sideLength)/ 12f)
    );

    private Vector3[] _localVertices => new Vector3[]
    {
        new(0.5f, 0.5f, 0.5f),
        new(0.5f, 0.5f, -0.5f),
        new(0.5f, -0.5f, 0.5f),
        new(0.5f, -0.5f, -0.5f),
        new(-0.5f, 0.5f, 0.5f),
        new(-0.5f, 0.5f, -0.5f),
        new(-0.5f, -0.5f, 0.5f),
        new(-0.5f, -0.5f, -0.5f)
    };
}

