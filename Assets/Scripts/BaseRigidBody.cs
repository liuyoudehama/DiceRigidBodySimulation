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
    public float ks;  // Not used in impulse method
    public float kd;  // Not used in impulse method
    public float mu;  // Coefficient of friction
    public float restitution = 0.5f;  // Coefficient of restitution (bounciness)
    public float g = 9.81f;

    protected Vector3 position;
    protected Quaternion rotation;
    protected Vector3 linear_velocity;
    protected Vector3 angular_velocity;

    protected abstract Vector3[] LocalVertices { get; }
    protected abstract Matrix3x3 InertiaRefMatrix { get; }

    // Contact point structure
    private struct ContactPoint
    {
        public Vector3 position;        // World position of contact
        public Vector3 normal;          // Surface normal
        public float penetrationDepth;  // How deep the penetration is
        public Vector3 relativeVelocity; // Relative velocity at contact point
        public BaseRigidbody otherBody; // null for static geometry (ground/slope)
        
        public ContactPoint(Vector3 pos, Vector3 norm, float depth, Vector3 relVel, BaseRigidbody other = null)
        {
            position = pos;
            normal = norm;
            penetrationDepth = depth;
            relativeVelocity = relVel;
            otherBody = other;
        }
    }

    // Get all other rigidbodies in the scene
    private List<BaseRigidbody> GetOtherRigidbodies()
    {
        List<BaseRigidbody> others = new List<BaseRigidbody>();
        BaseRigidbody[] allBodies = FindObjectsOfType<BaseRigidbody>();
        
        foreach (var body in allBodies)
        {
            if (body != this && body.gameObject.name.StartsWith("White"))
            {
                others.Add(body);
            }
        }
        
        return others;
    }

    // Check collision between this body's vertex and another body
    private bool CheckVertexBodyCollision(Vector3 vertex, BaseRigidbody otherBody, 
                                         out Vector3 contactPoint, out Vector3 normal, out float depth)
    {
        contactPoint = Vector3.zero;
        normal = Vector3.zero;
        depth = 0f;

        // Simple sphere-based collision detection
        // Calculate the distance from vertex to other body's center
        Vector3 toVertex = vertex - otherBody.position;
        float distance = toVertex.magnitude;
        
        // Estimate radius based on vertices (rough approximation)
        float thisRadius = GetApproximateRadius();
        float otherRadius = otherBody.GetApproximateRadius();
        float combinedRadius = thisRadius + otherRadius;
        
        if (distance < combinedRadius)
        {
            // Collision detected
            depth = combinedRadius - distance;
            normal = toVertex.normalized;
            contactPoint = vertex - normal * depth * 0.5f; // Contact at midpoint
            return true;
        }
        
        return false;
    }

    // Get approximate radius of object based on vertices
    private float GetApproximateRadius()
    {
        float maxDist = 0f;
        foreach (var localVertex in LocalVertices)
        {
            float dist = localVertex.magnitude;
            if (dist > maxDist) maxDist = dist;
        }
        return maxDist;
    }

    private List<ContactPoint> GetAllContacts()
    {
        List<ContactPoint> contacts = new List<ContactPoint>();
        
        // Get slope and ground information
        Vector3 slopeNormal = slopedPlane.transform.up;
        Vector3 slopePoint = slopedPlane.transform.position;
        Vector3 groundNormal = Vector3.up;
        float groundHeight = 0f;
        
        // Check each vertex
        foreach (Vector3 localVertex in LocalVertices)
        {
            Vector3 worldVertex = rotation * localVertex + position;
            
            // Check ground collision
            float distToGround = worldVertex.y - groundHeight;
            if (distToGround < 0)
            {
                Vector3 vertexVel = GetPointVelocity(worldVertex);
                contacts.Add(new ContactPoint(
                    worldVertex,
                    groundNormal,
                    -distToGround,
                    vertexVel
                ));
                continue;
            }
            
            // Check slope collision
            Vector3 vertexToPlane = worldVertex - slopePoint;
            float distToSlope = Vector3.Dot(vertexToPlane, slopeNormal);
            
            if (distToSlope < 0)
            {
                Vector3 vertexVel = GetPointVelocity(worldVertex);
                contacts.Add(new ContactPoint(
                    worldVertex,
                    slopeNormal,
                    -distToSlope,
                    vertexVel
                ));
                continue;
            }
            
            // Check collision with other rigid bodies
            List<BaseRigidbody> others = GetOtherRigidbodies();
            foreach (var otherBody in others)
            {
                if (CheckVertexBodyCollision(worldVertex, otherBody, 
                    out Vector3 contactPos, out Vector3 contactNormal, out float contactDepth))
                {
                    // Calculate relative velocity
                    Vector3 thisVel = GetPointVelocity(worldVertex);
                    Vector3 otherVel = otherBody.GetPointVelocity(contactPos);
                    Vector3 relVel = thisVel - otherVel;
                    
                    contacts.Add(new ContactPoint(
                        contactPos,
                        contactNormal,
                        contactDepth,
                        relVel,
                        otherBody
                    ));
                    break; // One collision per vertex
                }
            }
        }
        
        return contacts;
    }

    // Get velocity of a point on the rigid body
    private Vector3 GetPointVelocity(Vector3 worldPoint)
    {
        Vector3 r = worldPoint - position;
        return linear_velocity + Vector3.Cross(angular_velocity, r);
    }

    // Apply impulse-based collision resolution
    private void ResolveCollisions()
    {
        List<ContactPoint> contacts = GetAllContacts();
        
        foreach (var contact in contacts)
        {
            // Position correction (push out of penetration)
            float correctionPercent = 0.8f; // How much to correct (0-1)
            float slop = 0.01f; // Allow small penetration to prevent jittering
            float correctionMagnitude = Mathf.Max(contact.penetrationDepth - slop, 0f) * correctionPercent;
            
            if (contact.otherBody == null)
            {
                // Static collision (ground/slope)
                position += contact.normal * correctionMagnitude;
            }
            else
            {
                // Dynamic collision (two bodies)
                float totalMass = mass + contact.otherBody.mass;
                float thisRatio = contact.otherBody.mass / totalMass;
                float otherRatio = mass / totalMass;
                
                position += contact.normal * correctionMagnitude * thisRatio;
                contact.otherBody.position -= contact.normal * correctionMagnitude * otherRatio;
            }
            
            // Calculate relative velocity at contact point
            Vector3 r = contact.position - position;
            Vector3 pointVel = linear_velocity + Vector3.Cross(angular_velocity, r);
            Vector3 relativeVel = contact.relativeVelocity;
            
            if (contact.otherBody != null)
            {
                Vector3 r_other = contact.position - contact.otherBody.position;
                Vector3 otherPointVel = contact.otherBody.linear_velocity + 
                                       Vector3.Cross(contact.otherBody.angular_velocity, r_other);
                relativeVel = pointVel - otherPointVel;
            }
            else
            {
                relativeVel = pointVel;
            }
            
            // Check if objects are separating
            float normalVel = Vector3.Dot(relativeVel, contact.normal);
            if (normalVel > 0) continue; // Already separating
            
            // Calculate impulse
            Vector3 rCrossN = Vector3.Cross(r, contact.normal);
            Matrix3x3 I_inv = GetWorldInertiaInverse();
            Vector3 angularFactor = I_inv * rCrossN;
            float denominator = 1f / mass + Vector3.Dot(Vector3.Cross(angularFactor, r), contact.normal);
            
            if (contact.otherBody != null)
            {
                Vector3 r_other = contact.position - contact.otherBody.position;
                Vector3 rCrossN_other = Vector3.Cross(r_other, contact.normal);
                Matrix3x3 I_inv_other = contact.otherBody.GetWorldInertiaInverse();
                Vector3 angularFactor_other = I_inv_other * rCrossN_other;
                denominator += 1f / contact.otherBody.mass + 
                              Vector3.Dot(Vector3.Cross(angularFactor_other, r_other), contact.normal);
            }
            
            float effectiveRestitution = contact.otherBody != null ? 
                (restitution + contact.otherBody.restitution) * 0.5f : restitution;
            
            float j = -(1f + effectiveRestitution) * normalVel / denominator;
            Vector3 impulse = j * contact.normal;
            
            // Apply normal impulse
            linear_velocity += impulse / mass;
            angular_velocity += I_inv * Vector3.Cross(r, impulse);
            
            if (contact.otherBody != null)
            {
                Vector3 r_other = contact.position - contact.otherBody.position;
                contact.otherBody.linear_velocity -= impulse / contact.otherBody.mass;
                contact.otherBody.angular_velocity -= contact.otherBody.GetWorldInertiaInverse() * 
                                                      Vector3.Cross(r_other, impulse);
            }
            
            // Apply friction
            Vector3 tangent = relativeVel - contact.normal * normalVel;
            if (tangent.magnitude > 1e-6f)
            {
                tangent.Normalize();
                
                float tangentVel = Vector3.Dot(relativeVel, tangent);
                Vector3 rCrossT = Vector3.Cross(r, tangent);
                Vector3 angularFactorT = I_inv * rCrossT;
                float denominatorT = 1f / mass + Vector3.Dot(Vector3.Cross(angularFactorT, r), tangent);
                
                if (contact.otherBody != null)
                {
                    Vector3 r_other = contact.position - contact.otherBody.position;
                    Vector3 rCrossT_other = Vector3.Cross(r_other, tangent);
                    Matrix3x3 I_inv_other = contact.otherBody.GetWorldInertiaInverse();
                    Vector3 angularFactorT_other = I_inv_other * rCrossT_other;
                    denominatorT += 1f / contact.otherBody.mass + 
                                   Vector3.Dot(Vector3.Cross(angularFactorT_other, r_other), tangent);
                }
                
                float jt = -tangentVel / denominatorT;
                float effectiveMu = contact.otherBody != null ? 
                    (mu + contact.otherBody.mu) * 0.5f : mu;
                
                // Coulomb friction
                jt = Mathf.Clamp(jt, -effectiveMu * j, effectiveMu * j);
                Vector3 frictionImpulse = jt * tangent;
                
                linear_velocity += frictionImpulse / mass;
                angular_velocity += I_inv * Vector3.Cross(r, frictionImpulse);
                
                if (contact.otherBody != null)
                {
                    Vector3 r_other = contact.position - contact.otherBody.position;
                    contact.otherBody.linear_velocity -= frictionImpulse / contact.otherBody.mass;
                    contact.otherBody.angular_velocity -= contact.otherBody.GetWorldInertiaInverse() * 
                                                          Vector3.Cross(r_other, frictionImpulse);
                }
            }
        }
    }

    private Matrix3x3 GetWorldInertiaInverse()
    {
        Matrix3x3 R = new Matrix3x3(rotation);
        Matrix3x3 RT = R.transpose;
        Matrix3x3 I_local = InertiaRefMatrix;
        Matrix3x3 I_world = R * I_local * RT;
        return I_world.inverse;
    }

    private void Integrate(float deltaTime)
    {
        // Step 1: Update linear position based on current velocity
        position += linear_velocity * deltaTime;
        
        // Step 2: Resolve collisions using impulses
        // This updates both linear_velocity and angular_velocity based on collision response
        ResolveCollisions();
        
        // Step 3: Update angular velocity considering gyroscopic effects (Euler's equation)
        // For better physics: τ = I·dω/dt + ω × (I·ω)
        // With no external torque: dω/dt = -I⁻¹(ω × (I·ω))
        
        // Toggle this flag to enable/disable gyroscopic effects
        bool useGyroscopicEffects = true;
        
        if (useGyroscopicEffects && angular_velocity.magnitude > 1e-6f)
        {
            Matrix3x3 I_world_inv = GetWorldInertiaInverse();
            Matrix3x3 R = new Matrix3x3(rotation);
            Matrix3x3 RT = R.transpose;
            Matrix3x3 I_local = InertiaRefMatrix;
            Matrix3x3 I_world = R * I_local * RT;
            
            Vector3 L = I_world * angular_velocity;  // Angular momentum
            Vector3 gyroscopicTorque = Vector3.Cross(angular_velocity, L);
            Vector3 angularAccel = I_world_inv * gyroscopicTorque;
            
            // Update angular velocity with gyroscopic effect
            angular_velocity += angularAccel * deltaTime;
        }
        
        // Step 4: Update rotation based on updated angular velocity
        if (angular_velocity.magnitude > 1e-6f)
        {
            float angle = angular_velocity.magnitude * deltaTime;
            Vector3 axis = angular_velocity.normalized;
            Quaternion deltaRotation = Quaternion.AngleAxis(angle * Mathf.Rad2Deg, axis);
            rotation = deltaRotation * rotation;
            rotation.Normalize();
        }
        
        // Step 5: Apply gravity AFTER collision resolution
        Vector3 gravityAcceleration = new Vector3(0, -g, 0);
        linear_velocity += gravityAcceleration * deltaTime;
    }

    public void AdvanceTimeStep()
    {
        Integrate(controller.dt);
    }

    public void ResetState()
    {
        position = initialPosition;
        linear_velocity = initialVelocity;
        rotation = Quaternion.Euler(initialRotation);
        angular_velocity = Vector3.zero;
    }

    void Start()
    {
        ResetState();
    }

    void FixedUpdate()
    {
        if (!controller.simPaused)
        {
            AdvanceTimeStep();
        }
        transform.position = position;
        transform.rotation = rotation;
        Time.fixedDeltaTime = controller.dt;
    }
}