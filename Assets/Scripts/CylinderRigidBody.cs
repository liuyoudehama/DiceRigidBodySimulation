using UnityEngine;

public class CylinderRigidBody : BaseRigidbody
{
    protected override Vector3[] LocalVertices => _localVertices;

    private float r = 0.5f;
    private float h = 1.0f;

    protected override Matrix3x3 InertiaRefMatrix => new Matrix3x3(
        new Vector3(mass * (3f * r * r + h * h)/12f, 0, 0),
        new Vector3(0, mass * (r * r)/ 12f, 0),
        new Vector3(0, 0, mass * (3f * r * r + h * h)/ 12f)
    );

    private Vector3[] _localVertices = new Vector3[]
    {
        new(-0.475529f, -1.000000f, -0.154509f),
        new(-0.404509f, -1.000000f, -0.293893f),
        new(-0.293893f, -1.000000f, -0.404509f),
        new(-0.154509f, -1.000000f, -0.475529f),
        new(0.000000f, -1.000000f, -0.500000f),
        new(0.154509f, -1.000000f, -0.475529f),
        new(0.293893f, -1.000000f, -0.404509f),
        new(0.404509f, -1.000000f, -0.293893f),
        new(0.475528f, -1.000000f, -0.154509f),
        new(0.500000f, -1.000000f, 0.000000f),
        new(0.475528f, -1.000000f, 0.154509f),
        new(0.404509f, -1.000000f, 0.293893f),
        new(0.293893f, -1.000000f, 0.404509f),
        new(0.154509f, -1.000000f, 0.475528f),
        new(0.000000f, -1.000000f, 0.500000f),
        new(-0.154509f, -1.000000f, 0.475528f),
        new(-0.293893f, -1.000000f, 0.404509f),
        new(-0.404509f, -1.000000f, 0.293893f),
        new(-0.475528f, -1.000000f, 0.154509f),
        new(-0.500000f, -1.000000f, 0.000000f),
        new(-0.475529f, 1.000000f, -0.154509f),
        new(-0.404509f, 1.000000f, -0.293893f),
        new(-0.293893f, 1.000000f, -0.404509f),
        new(-0.154509f, 1.000000f, -0.475529f),
        new(0.000000f, 1.000000f, -0.500000f),
        new(0.154509f, 1.000000f, -0.475529f),
        new(0.293893f, 1.000000f, -0.404509f),
        new(0.404509f, 1.000000f, -0.293893f),
        new(0.475528f, 1.000000f, -0.154509f),
        new(0.500000f, 1.000000f, 0.000000f),
        new(0.475528f, 1.000000f, 0.154509f),
        new(0.404509f, 1.000000f, 0.293893f),
        new(0.293893f, 1.000000f, 0.404509f),
        new(0.154509f, 1.000000f, 0.475528f),
        new(0.000000f, 1.000000f, 0.500000f),
        new(-0.154509f, 1.000000f, 0.475528f),
        new(-0.293893f, 1.000000f, 0.404509f),
        new(-0.404509f, 1.000000f, 0.293893f),
        new(-0.475528f, 1.000000f, 0.154509f),
        new(-0.500000f, 1.000000f, 0.000000f),
        new(0.000000f, -1.000000f, 0.000000f),
        new(0.000000f, 1.000000f, 0.000000f),
        new(0.500000f, -1.000000f, 0.000000f),
        new(0.500000f, 1.000000f, 0.000000f),
        new(-0.500000f, -1.000000f, 0.000000f),
        new(-0.500000f, 1.000000f, 0.000000f),
        new(-0.475529f, 1.000000f, -0.154509f),
        new(-0.475529f, -1.000000f, -0.154509f),
        new(-0.404509f, -1.000000f, -0.293893f),
        new(-0.475529f, -1.000000f, -0.154509f),
        new(-0.293893f, -1.000000f, -0.404509f),
        new(-0.154509f, -1.000000f, -0.475529f),
        new(0.000000f, -1.000000f, -0.500000f),
        new(0.154509f, -1.000000f, -0.475529f),
        new(0.293893f, -1.000000f, -0.404509f),
        new(0.404509f, -1.000000f, -0.293893f),
        new(0.475528f, -1.000000f, -0.154509f),
        new(0.500000f, -1.000000f, 0.000000f),
        new(0.475528f, -1.000000f, 0.154509f),
        new(0.404509f, -1.000000f, 0.293893f),
        new(0.293893f, -1.000000f, 0.404509f),
        new(0.154509f, -1.000000f, 0.475528f),
        new(0.000000f, -1.000000f, 0.500000f),
        new(-0.154509f, -1.000000f, 0.475528f),
        new(-0.293893f, -1.000000f, 0.404509f),
        new(-0.404509f, -1.000000f, 0.293893f),
        new(-0.475528f, -1.000000f, 0.154509f),
        new(-0.500000f, -1.000000f, 0.000000f),
        new(-0.475529f, 1.000000f, -0.154509f),
        new(-0.404509f, 1.000000f, -0.293893f),
        new(-0.293893f, 1.000000f, -0.404509f),
        new(-0.154509f, 1.000000f, -0.475529f),
        new(0.000000f, 1.000000f, -0.500000f),
        new(0.154509f, 1.000000f, -0.475529f),
        new(0.293893f, 1.000000f, -0.404509f),
        new(0.404509f, 1.000000f, -0.293893f),
        new(0.475528f, 1.000000f, -0.154509f),
        new(0.500000f, 1.000000f, 0.000000f),
        new(0.475528f, 1.000000f, 0.154509f),
        new(0.404509f, 1.000000f, 0.293893f),
        new(0.293893f, 1.000000f, 0.404509f),
        new(0.154509f, 1.000000f, 0.475528f),
        new(0.000000f, 1.000000f, 0.500000f),
        new(-0.154509f, 1.000000f, 0.475528f),
        new(-0.293893f, 1.000000f, 0.404509f),
        new(-0.404509f, 1.000000f, 0.293893f),
        new(-0.475528f, 1.000000f, 0.154509f),
        new(-0.500000f, 1.000000f, 0.000000f),
    };

    // Cylinder SDF: assumes cylinder is aligned with Y-axis in local space
    // Height = 2.0 (from -1 to +1), Radius = 0.5
    protected override float ComputeSDF(Vector3 worldPoint)
    {
        // Transform world point to local space
        Vector3 localPoint = Quaternion.Inverse(m_core_sim_state_rotation) * (worldPoint - m_core_sim_state_position);
        
        // Cylinder aligned with Y axis
        // Distance to circular cross-section in XZ plane
        float distToAxis = new Vector2(localPoint.x, localPoint.z).magnitude - r;
        
        // Distance to top/bottom caps
        float distToCaps = Mathf.Abs(localPoint.y) - h;
        
        // Combine distances
        // If inside cylinder body (both negative), return the least negative (closest to surface)
        // If outside, compute Euclidean distance
        if (distToAxis < 0 && distToCaps < 0)
        {
            // Inside cylinder
            return Mathf.Max(distToAxis, distToCaps);
        }
        else
        {
            // Outside cylinder
            return new Vector2(Mathf.Max(distToAxis, 0), Mathf.Max(distToCaps, 0)).magnitude;
        }
    }

    // Compute gradient of SDF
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