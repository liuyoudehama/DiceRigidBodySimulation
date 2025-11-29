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

    // Box SDF: returns signed distance to box surface
    // Negative = inside, Positive = outside, 0 = on surface
    protected override float ComputeSDF(Vector3 worldPoint)
    {
        // Transform world point to local space
        Vector3 localPoint = Quaternion.Inverse(m_core_sim_state_rotation) * (worldPoint - m_core_sim_state_position);
        
        // Half extents of the box
        Vector3 halfExtents = new Vector3(sideLength * 0.5f, sideLength * 0.5f, sideLength * 0.5f);
        
        // Distance from center to each face
        Vector3 d = new Vector3(
            Mathf.Abs(localPoint.x) - halfExtents.x,
            Mathf.Abs(localPoint.y) - halfExtents.y,
            Mathf.Abs(localPoint.z) - halfExtents.z
        );
        
        // Outside distance
        float outsideDist = new Vector3(
            Mathf.Max(d.x, 0),
            Mathf.Max(d.y, 0),
            Mathf.Max(d.z, 0)
        ).magnitude;
        
        // Inside distance (negative)
        float insideDist = Mathf.Min(Mathf.Max(d.x, Mathf.Max(d.y, d.z)), 0f);
        
        return outsideDist + insideDist;
    }

    // Compute gradient of SDF (surface normal direction)
    protected override Vector3 ComputeSDFGradient(Vector3 worldPoint)
    {
        // Numerical gradient using central differences
        float epsilon = 0.001f;
        
        float dx = (ComputeSDF(worldPoint + new Vector3(epsilon, 0, 0)) - 
                   ComputeSDF(worldPoint - new Vector3(epsilon, 0, 0))) / (2f * epsilon);
        float dy = (ComputeSDF(worldPoint + new Vector3(0, epsilon, 0)) - 
                   ComputeSDF(worldPoint - new Vector3(0, epsilon, 0))) / (2f * epsilon);
        float dz = (ComputeSDF(worldPoint + new Vector3(0, 0, epsilon)) - 
                   ComputeSDF(worldPoint - new Vector3(0, 0, epsilon))) / (2f * epsilon);
        
        return new Vector3(dx, dy, dz);
    }
}