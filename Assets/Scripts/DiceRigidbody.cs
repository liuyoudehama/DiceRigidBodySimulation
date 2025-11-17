using UnityEngine;

public class DiceRigidbody : BaseRigidbody
{
    protected override Vector3[] LocalVertices => _localVertices;

    private float sideLength = 1.0f;
    
    protected override Matrix3x3 InertiaRefMatrix => new Matrix3x3(
        /*** Part 1: Inertia matrix of the dice ***/
        Vector3.zero,
        Vector3.zero,
        Vector3.zero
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

