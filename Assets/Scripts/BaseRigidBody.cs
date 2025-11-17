using System.Collections.Generic;
using UnityEngine;

public abstract class BaseRigidbody : MonoBehaviour
{
    public StateController controller;

    public GameObject slopedPlane;

    public Vector3 initialPosition;
    public Vector3 initialRotation;
    public Vector3 initialVelocity;

    public float mass;
    public float ks;
    public float kd;
    public float mu;
    public float g = 9.81f;

    protected Vector3 position;
    protected Quaternion rotation;
    protected Vector3 linear_velocity;
    protected Vector3 angular_velocity;

    protected abstract Vector3[] LocalVertices { get; }
    protected abstract Matrix3x3 InertiaRefMatrix { get; }

    private List<(Vector3, Vector3, float)> GetCollidedVertices()
    {
        Debug.Log("calling BaseRigidbody::GetCollidedVertices");
        // Each tuple contains: collided vertex, surface normal, penetration depth
        List<(Vector3, Vector3, float)> CollidedVertices = new List<(Vector3, Vector3, float)>();

        /*** Part 2: Collision Detection with the slope and ground ***/
        /*** part 2 coding ends ***/

        return CollidedVertices;
    }

    private (Vector3, Vector3) ComputeForceAndTorque()
    {
        Debug.Log("calling BaseRigidbody::ComputeForceAndTorque");
        Vector3 netForce = Vector3.zero;
        Vector3 netTorque = Vector3.zero;

        /*** Part 3: Calculate Forces and Torques ***/
        /*** part 3 coding ends ***/

        return (netForce, netTorque);
    }

    private void Integrate(float deltaTime)
    {
        Debug.Log("calling BaseRigidbody::Integrate");
        var (force, torque) = ComputeForceAndTorque();

        /*** Part 4: Integrate Timestep ***/
        /*** part 4 coding ends ***/
    }

    public void AdvanceTimeStep()
    {
        Debug.Log("calling BaseRigidbody::AdvanceTimeStep");
        Integrate(controller.dt);
    }

    public void ResetState()
    {
        Debug.Log("calling BaseRigidbody::ResetState");
        position = initialPosition;
        linear_velocity = initialVelocity;
        rotation = Quaternion.Euler(initialRotation);
        angular_velocity = Vector3.zero;
    }

    // Start is called before the first frame update
    void Start()
    {
        Debug.Log("calling BaseRigidbody::Start");
        ResetState();
    }

    // FixedUpdate is called every fixed frame-rate frame
    // Read more here: https://docs.unity3d.com/ScriptReference/MonoBehaviour.FixedUpdate.html
    void FixedUpdate()
    {
        Debug.Log("calling BaseRigidbody::FixedUpdate");
        if (!controller.simPaused)
        {
            AdvanceTimeStep();
        }
        transform.position = position;
        transform.rotation = rotation;
        Time.fixedDeltaTime = controller.dt;
    }
}
