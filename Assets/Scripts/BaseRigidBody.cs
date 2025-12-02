using System.Collections.Generic;
using UnityEngine;

public abstract class BaseRigidbody : MonoBehaviour
{
    /*
    --------------------------------------------------------------------------------------------------------------------
    */

    // Part 1: Rigid body initial simulation states
    public Vector3 m_init_position;
    public Vector3 m_init_rotation;
    public Vector3 m_init_velocity;

    // Part 2: Rigid body core simulation state
    protected Vector3 m_core_sim_state_position;
    protected Quaternion m_core_sim_state_rotation;

    protected Vector3 m_core_sim_state_linear_velocity_last;
    protected Vector3 m_core_sim_state_angular_velocity_last;

    protected Vector3 m_core_sim_state_linear_velocity_current;
    protected Vector3 m_core_sim_state_angular_velocity_current;

    // Part 3: Physical properties and parameters
    // Part 3.1: Geometries
    protected abstract float ComputeSDF(Vector3 worldPoint);
    protected abstract Vector3 ComputeSDFGradient(Vector3 worldPoint);
    protected abstract Vector3[] LocalVertices { get; }
    // Part 3.2: Physical properties
    protected abstract Matrix3x3 InertiaRefMatrix { get; }

    public float mass;
    public float ks;  // Not used in impulse method
    public float kd;  // Not used in impulse method
    public float mu;  // Coefficient of friction
    public float restitution = 0.5f;  // Coefficient of restitution (e), 0 = inelastic, 1 = elastic
    public float collisionThreshold = 0.02f;  // Distance threshold for collision detection
    // Note: This Threshold must larger than g * frame_dt!!!
    public float minVelocityThreshold = 0.08f;  // Below this, treat as resting contact
    public float g = 9.81f;

    // Part 4: Physical simulation toggles
    public bool usePositionCorrection = false;  // Toggle for Baumgarte stabilization
    public bool useGyroscopicEffects = false;  // Toggle for gyroscopic effects (can be unstable)
    public bool useContactReduction = false; // Toggle for contact point reduction


    // Part 5: Rigid body interaction controllers
    public StateController controller;
    public GameObject slopedPlane;
    

    /*
    ------------------------------------------------------------------------------------------------------------------
    */


    // Collision Contact point structure
    private struct CollisionVertex
    {
        public Vector3 CV_position_world;
        public Vector3 CV_normal;
        public float CV_penetration_depth;
        public BaseRigidbody CV_other_collsion_rigidbody;
        
        public CollisionVertex(Vector3 pos, Vector3 norm, float depth, BaseRigidbody other = null)
        {
            CV_position_world = pos;
            CV_normal = norm;
            CV_penetration_depth = depth;
            CV_other_collsion_rigidbody = other;
        }
    }


    /*
    ------------------------------------------------------------------------------------------------------------------
    */

    // Unity Callbacks and Simulation Routines
    
    void Start()
    {
        ResetState();
    }

    public void ResetState()
    {
        m_core_sim_state_position = m_init_position;
        m_core_sim_state_rotation = Quaternion.Euler(m_init_rotation);

        Debug.Log($"Reset BodyName:{gameObject.name} Position to {m_core_sim_state_position} and Rotation to {m_core_sim_state_rotation.eulerAngles}");

        m_core_sim_state_linear_velocity_last = m_init_velocity;
        m_core_sim_state_angular_velocity_last = Vector3.zero;

        m_core_sim_state_linear_velocity_current = m_init_velocity;
        m_core_sim_state_angular_velocity_current = Vector3.zero;
    }

    void FixedUpdate()
    {
        if (!controller.simPaused)
        {
            AdvanceTimeStep();
        }
        transform.position = m_core_sim_state_position;
        transform.rotation = m_core_sim_state_rotation;
        Time.fixedDeltaTime = controller.dt;
    }

    public void AdvanceTimeStep()
    {
        Integrate(controller.dt);
        m_core_sim_state_linear_velocity_last = m_core_sim_state_linear_velocity_current;
        m_core_sim_state_angular_velocity_last = m_core_sim_state_angular_velocity_current;
    }
    
    /*
    ------------------------------------------------------------------------------------------------------------------
    */

    // Key Simulation Methods
    private void Integrate(float deltaTime)
    {
        Debug.Log($"Integrating BodyName:{gameObject.name} at Position: {m_core_sim_state_position} with Velocity: {m_core_sim_state_linear_velocity_current}");
        // Step 2: Resolve collisions using impulses
        Debug.Log("11111111");
        bool have_collision = ResolveCollisions();

        // Step 3: Update angular velocity considering gyroscopic effects
        if (useGyroscopicEffects && m_core_sim_state_angular_velocity_current.magnitude > 1e-6f)
        {
            Matrix3x3 I_world_inv = GetWorldInertiaInverse();
            Matrix3x3 R = new Matrix3x3(m_core_sim_state_rotation);
            Matrix3x3 RT = R.transpose;
            Matrix3x3 I_local = InertiaRefMatrix;
            Matrix3x3 I_world = R * I_local * RT;
            
            Vector3 L = I_world * m_core_sim_state_angular_velocity_current;
            Vector3 gyroscopicTorque = Vector3.Cross(m_core_sim_state_angular_velocity_current, L);
            Vector3 angularAccel = I_world_inv * gyroscopicTorque;
            
            m_core_sim_state_angular_velocity_current += angularAccel * deltaTime;
        }
        
        // Step 4: Update rotation based on updated angular velocity
        if (m_core_sim_state_angular_velocity_current.magnitude > 1e-6f)
        {
            float angle = m_core_sim_state_angular_velocity_current.magnitude * deltaTime;
            Vector3 axis = m_core_sim_state_angular_velocity_current.normalized;
            Quaternion deltaRotation = Quaternion.AngleAxis(angle * Mathf.Rad2Deg, axis);
            m_core_sim_state_rotation = deltaRotation * m_core_sim_state_rotation;
            m_core_sim_state_rotation.Normalize();
        }
        
        // Step 5: Apply gravity AFTER collision resolution
        if(!have_collision || m_core_sim_state_linear_velocity_current.magnitude > minVelocityThreshold )
        {
            Vector3 gravityAcceleration = new Vector3(0, -g, 0);
            m_core_sim_state_linear_velocity_current += gravityAcceleration * deltaTime;

            Debug.Log($"Applied gravity to BodyName:{gameObject.name}, New Velocity: {m_core_sim_state_linear_velocity_current}");
            Debug.Log($"BodyName:{gameObject.name} Position: {m_core_sim_state_position}, Velocity: {m_core_sim_state_linear_velocity_current}");
        }
        /*
            m_core_sim_state_linear_velocity_current updated, now update position
        */
        Debug.Log($"minVelocityThreshold = {minVelocityThreshold}");
        if(m_core_sim_state_linear_velocity_current.magnitude > minVelocityThreshold)
        {
            Debug.Log($"Updating Position of BodyName:{gameObject.name} from {m_core_sim_state_position} by Velocity: {m_core_sim_state_linear_velocity_current} over dt: {deltaTime}");
            m_core_sim_state_position += m_core_sim_state_linear_velocity_current * deltaTime;
        }
        else
        {
            m_core_sim_state_linear_velocity_current = Vector3.zero;
            Debug.Log($"BodyName:{gameObject.name} is resting. Setting Velocity to zero.");
        }
    }
    
    private bool ResolveCollisions()
    {
        List<CollisionVertex> contacts = GetAllContacts();

        if(contacts.Count > 0)
        {   
            Debug.Log($"Collision Detected on BodyName:{gameObject.name}");
            Debug.Log($"BodyName:{gameObject.name} KineticEnergy before collision resolution: {GetKineticEnergy()}");
        }
        if (contacts.Count == 0)
        {
            Debug.Log($"No Collision on BodyName:{gameObject.name}");
            return false; // No collisions to resolve
        }

        if(useContactReduction)
        {
            Debug.Log("using contact reduction");
            CollisionVertex equivlent_contact = ReduceContacts(contacts);
            contacts.Clear();
            contacts.Add(equivlent_contact);
        }

        foreach (var contact in contacts)
        {
            // Optional: Position correction (Baumgarte stabilization)
            // This is a numerical fix, not physics
            Debug.Log("position 1");
            positionCorrection(usePositionCorrection, contact);
            Debug.Log("position 2");
            
            // Apply collision impulse
            getSelfsideVerticeVelocityAndForceArm(contact, out Vector3 vertice_velocity_self_side, out Vector3 vertice_force_arm_self_side);
            Debug.Log("position 3");

            getOthersideVerticeVelocityAndForceArm(contact, out Vector3 vertice_velocity_other_side, out Vector3 vertice_force_arm_other_side);
            Debug.Log("position 4");
            
            getVerticeRelativeVelocities(contact, vertice_velocity_self_side, vertice_velocity_other_side, out Vector3 vertice_velocity_relative, out float vertice_relative_velocity_normal, out Vector3 vertice_velocity_tangent);
            Debug.Log("position 5");
            if (vertice_relative_velocity_normal > 0)
            {
                Debug.Log($"Skipping separating contact for BodyName:{gameObject.name}, NormalVel: {vertice_relative_velocity_normal}, KineticEnergy: {GetKineticEnergy()}");
                continue;
            }
            Debug.Log("position 6");
            float j_collision = applyCollisionImpulseOnContactVertice(contact, vertice_force_arm_self_side, vertice_force_arm_other_side , vertice_relative_velocity_normal);
            // Apply friction impulse using Collision impulse magnitude
            Debug.Log("position 7");
            applyFractionImpulseOnContactVertice(contact, vertice_force_arm_self_side, vertice_velocity_tangent, j_collision);
        }

        return true;
    }

    private List<CollisionVertex> GetAllContacts()
    {
        List<CollisionVertex> contacts = new List<CollisionVertex>();
        
        // Get slope and ground information
        Vector3 slopeNormal = slopedPlane.transform.up;
        Vector3 slopePoint = slopedPlane.transform.position;
        Vector3 groundNormal = Vector3.up;
        float groundHeight = 0f;
        
        // Check each vertex
        foreach (Vector3 localVertex in LocalVertices)
        {
            Vector3 worldVertex = m_core_sim_state_rotation * localVertex + m_core_sim_state_position;
            
            // Check ground collision
            float distToGround = worldVertex.y - groundHeight;
            if (distToGround < collisionThreshold)
            {
                contacts.Add(new CollisionVertex(
                    worldVertex,
                    groundNormal,
                    collisionThreshold - distToGround
                ));
            }
            
            // Check slope collision
            Vector3 vertexToPlane = worldVertex - slopePoint;
            float distToSlope = Vector3.Dot(vertexToPlane, slopeNormal);
            
            if (distToSlope < collisionThreshold)
            {
                contacts.Add(new CollisionVertex(
                    worldVertex,
                    slopeNormal,
                    collisionThreshold - distToSlope
                ));
            }
            
            // Check collision with other rigid bodies (always check, don't skip)
            List<BaseRigidbody> others = GetOtherRigidbodies();
            foreach (var otherBody in others)
            {
                if (CheckVertexBodyCollision(worldVertex, otherBody, 
                    out Vector3 contactPos, out Vector3 contactNormal, out float contactDepth))
                {
                    Debug.Log($"Detected collision between BodyName:{gameObject.name} vertex and BodyName:{otherBody.gameObject.name}");
                    contacts.Add(new CollisionVertex(
                        contactPos,
                        contactNormal,
                        contactDepth,
                        otherBody
                    ));
                }
            }
        }
        
        return contacts;
    }

    // Reduce multiple contacts to equivalent contact point
    private CollisionVertex ReduceContacts(List<CollisionVertex> contacts)
    {
        if (contacts.Count == 1)
        {
            return contacts[0];
        }
        
        // Calculate average position (center of contact patch)
        Vector3 avgPosition = Vector3.zero;
        Vector3 avgNormal = Vector3.zero;
        float avgDepth = 0f;
        
        foreach (var contact in contacts)
        {
            avgPosition += contact.CV_position_world;
            avgNormal += contact.CV_normal;
            avgDepth += contact.CV_penetration_depth;
        }
        
        avgPosition /= contacts.Count;
        avgNormal.Normalize();  // Average normal direction
        avgDepth /= contacts.Count;
        
        // Check if all contacts are with the same other body
        BaseRigidbody otherBody = contacts[0].CV_other_collsion_rigidbody;
        for (int i = 1; i < contacts.Count; i++)
        {
            if (contacts[i].CV_other_collsion_rigidbody != otherBody)
            {
                // Mixed contacts - set to null (treat as static)
                otherBody = null;
                break;
            }
        }
        
        return new CollisionVertex(avgPosition, avgNormal, avgDepth, otherBody);
    }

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

    // Check collision between this body's vertex and another body using SDF
    private bool CheckVertexBodyCollision(Vector3 vertex, BaseRigidbody otherBody, 
                                         out Vector3 contactPoint, out Vector3 normal, out float depth)
    {
        contactPoint = vertex;
        
        // CRITICAL: Only check collision if this object's instance ID is less than the other's
        // This prevents double-counting collisions (A->B and B->A)
        // Exception: We still detect the collision but only the lower ID object will resolve it
        
        // Use the other body's SDF to check if this vertex is inside
        float sdf = otherBody.ComputeSDF(vertex);
        
        if (sdf < collisionThreshold)
        {
            // Only process if we are the "owner" of this collision pair
            if (GetInstanceID() >= otherBody.GetInstanceID())
            {
                depth = 0f;
                normal = Vector3.zero;
                return false; // Detected but don't process
            }
            
            depth = collisionThreshold - sdf;
            // Normal points from other body's surface toward the vertex (outward from other body)
            normal = otherBody.ComputeSDFGradient(vertex).normalized;
            if (normal.magnitude < 0.1f)
            {
                // Gradient is zero, use direction from other body's center
                normal = (vertex - otherBody.m_core_sim_state_position).normalized;
            }
            return true;
        }
        
        depth = 0f;
        normal = Vector3.zero;
        return false;
    }

    private float GetKineticEnergy()
    {
        float linearKE = 0.5f * mass * m_core_sim_state_linear_velocity_current.sqrMagnitude;
        Matrix3x3 I_world = GetWorldInertiaInverse().inverse;
        float angularKE = 0.5f * Vector3.Dot(m_core_sim_state_angular_velocity_current, I_world * m_core_sim_state_angular_velocity_current);
        return linearKE + angularKE;
    }

    private Vector3 GetPointVelocity(Vector3 worldPoint)
    {
        Vector3 r = worldPoint - m_core_sim_state_position;
        return m_core_sim_state_linear_velocity_current + Vector3.Cross(m_core_sim_state_angular_velocity_current, r);
    }
    
    private Matrix3x3 GetWorldInertiaInverse()
    {
        Matrix3x3 R = new Matrix3x3(m_core_sim_state_rotation);
        Matrix3x3 RT = R.transpose;
        Matrix3x3 I_local = InertiaRefMatrix;
        Matrix3x3 I_world = R * I_local * RT;
        return I_world.inverse;
    }

    void positionCorrection(bool usePositionCorrection, CollisionVertex contact)
    {
        if (usePositionCorrection && contact.CV_penetration_depth > 0.001f)
        {
            float correctionPercent = 0.2f;
            float slop = 0.01f;
            float correctionMagnitude = Mathf.Max(contact.CV_penetration_depth - slop, 0f) * correctionPercent;
            
            if (contact.CV_other_collsion_rigidbody == null)
            {
                // Static collision
                m_core_sim_state_position += contact.CV_normal * correctionMagnitude;
            }
            else
            {
                // Dynamic collision
                float totalMass = mass + contact.CV_other_collsion_rigidbody.mass;
                float thisRatio = contact.CV_other_collsion_rigidbody.mass / totalMass;
                float otherRatio = mass / totalMass;
                
                m_core_sim_state_position += contact.CV_normal * correctionMagnitude * thisRatio;
                contact.CV_other_collsion_rigidbody.m_core_sim_state_position -= contact.CV_normal * correctionMagnitude * otherRatio;
            }
        }
    }

    void getSelfsideVerticeVelocityAndForceArm(CollisionVertex contact, out Vector3 vertice_velocity_self_side, out Vector3 vertice_force_arm_self_side)
    {
        vertice_force_arm_self_side = contact.CV_position_world - m_core_sim_state_position;
        // vertice_velocity_self_side = m_core_sim_state_linear_velocity_last + Vector3.Cross(m_core_sim_state_angular_velocity_last, vertice_force_arm_self_side);
        vertice_velocity_self_side = m_core_sim_state_linear_velocity_current + Vector3.Cross(m_core_sim_state_angular_velocity_last, vertice_force_arm_self_side);
    }

    void getOthersideVerticeVelocityAndForceArm(CollisionVertex contact, out Vector3 vertice_velocity_other_side, out Vector3 vertice_force_arm_other_side)
    {
        vertice_velocity_other_side = Vector3.zero;
        vertice_force_arm_other_side = Vector3.zero;

        if (contact.CV_other_collsion_rigidbody!= null)
        {
            vertice_force_arm_other_side = contact.CV_position_world - contact.CV_other_collsion_rigidbody.m_core_sim_state_position;
            // velocity of the vertice on the contacting point of other body
            // vertice_velocity_other_side = contact.CV_other_collsion_rigidbody.m_core_sim_state_linear_velocity_last + Vector3.Cross(contact.CV_other_collsion_rigidbody.m_core_sim_state_angular_velocity_last, vertice_force_arm_other_side);
            vertice_velocity_other_side = contact.CV_other_collsion_rigidbody.m_core_sim_state_linear_velocity_current + Vector3.Cross(contact.CV_other_collsion_rigidbody.m_core_sim_state_angular_velocity_last, vertice_force_arm_other_side);
        }
    }

    void getVerticeRelativeVelocities(CollisionVertex contact, Vector3 vertice_velocity_self_side, Vector3 vertice_velocity_other_side, out Vector3 vertice_velocity_relative, out float vertice_relative_velocity_normal, out Vector3 vertice_velocity_tangent)
    {
        vertice_velocity_relative = vertice_velocity_self_side - vertice_velocity_other_side;
        vertice_relative_velocity_normal = Vector3.Dot(vertice_velocity_relative, contact.CV_normal);
        vertice_velocity_tangent = vertice_velocity_relative - contact.CV_normal * vertice_relative_velocity_normal;
    }

    float applyCollisionImpulseOnContactVertice(CollisionVertex contact, Vector3 vertice_force_arm_self_side, Vector3 vertice_force_arm_other_side , float vertice_relative_velocity_normal)
    {
        // 1.rotation term self side
        Vector3 r_cross_n_self = Vector3.Cross(vertice_force_arm_self_side, contact.CV_normal);
        Matrix3x3 I_inv_self = GetWorldInertiaInverse();
        float rotation_item_self = Vector3.Dot(Vector3.Cross(I_inv_self * r_cross_n_self, vertice_force_arm_self_side), contact.CV_normal);
        Debug.Log("position 61");
        
        // 2.mass_other
        float mass_other = contact.CV_other_collsion_rigidbody != null ? contact.CV_other_collsion_rigidbody.mass : float.PositiveInfinity;
        Debug.Log("position 62");

        // 3.rotation term other side
        float rotation_item_other = 0f;
        if (contact.CV_other_collsion_rigidbody != null)
        {
            Vector3 rCrossN_other = Vector3.Cross(vertice_force_arm_other_side, contact.CV_normal);
            Matrix3x3 I_inv_other = contact.CV_other_collsion_rigidbody.GetWorldInertiaInverse();
            Vector3 angularFactor_other = I_inv_other * rCrossN_other;
            Vector3.Dot(Vector3.Cross(angularFactor_other, vertice_force_arm_other_side), contact.CV_normal);
        }
        Debug.Log("position 63");

        // Normal impulse magnitude -> combine 1,2,3
        float denominator = 1f/mass + 1f/mass_other + rotation_item_self + rotation_item_other;
        float j = -(1f + restitution) * vertice_relative_velocity_normal / denominator;
        Debug.Log($"Calculated normal impulse magnitude j: {j} for BodyName:{gameObject.name}");
        Debug.Log($"denominator value is :{denominator} for BodyName:{gameObject.name}");
        Debug.Log($"mass value is :{mass} for BodyName:{gameObject.name}");
        Debug.Log($"rotation_item_self value is :{rotation_item_self} for BodyName:{gameObject.name}");
        Debug.Log($"rotation_item_other value is :{rotation_item_other} for BodyName:{gameObject.name}");
        Debug.Log("position 64");
        
        // post process impulse 
        float j_collision = Mathf.Max(j, 0f);
        Vector3 impulse = j_collision * contact.CV_normal;

        Debug.Log("position 65");

        // Apply impulse to self side
        m_core_sim_state_linear_velocity_current += impulse / mass;
        Debug.Log($"Velocity change is :{impulse / mass} for BodyName:{gameObject.name}");

        m_core_sim_state_angular_velocity_current += I_inv_self * Vector3.Cross(vertice_force_arm_self_side, impulse);
        Debug.Log($"Applied normal impulse to BodyName:{gameObject.name}, Impulse: {impulse}, New Velocity: {m_core_sim_state_linear_velocity_current}");
        
        Debug.Log("position 66");

        // Apply impulse to other side
        if (contact.CV_other_collsion_rigidbody != null)
        {
            contact.CV_other_collsion_rigidbody.m_core_sim_state_linear_velocity_current -= impulse / contact.CV_other_collsion_rigidbody.mass;
            contact.CV_other_collsion_rigidbody.m_core_sim_state_angular_velocity_current -= contact.CV_other_collsion_rigidbody.GetWorldInertiaInverse() * Vector3.Cross(vertice_force_arm_other_side, impulse);
        }

        return j_collision;
    }

    void applyFractionImpulseOnContactVertice(CollisionVertex contact, Vector3 vertice_force_arm_self_side, Vector3 vertice_velocity_tangent, float j)
    {
        if (vertice_velocity_tangent.magnitude < 1e-6f)
        {
            return;
        }
    
        Vector3 rCrossT = Vector3.Cross(vertice_force_arm_self_side, vertice_velocity_tangent);
        Matrix3x3 I_inv_self = GetWorldInertiaInverse();
        Vector3 angularFactorT = I_inv_self * rCrossT;
        float denominatorT = 1f / mass + Vector3.Dot(Vector3.Cross(angularFactorT, vertice_force_arm_self_side), vertice_velocity_tangent);
        
        if (contact.CV_other_collsion_rigidbody != null)
        {
            Vector3 r_other = contact.CV_position_world - contact.CV_other_collsion_rigidbody.m_core_sim_state_position;
            Vector3 rCrossT_other = Vector3.Cross(r_other, vertice_velocity_tangent);
            Matrix3x3 I_inv_other = contact.CV_other_collsion_rigidbody.GetWorldInertiaInverse();
            Vector3 angularFactorT_other = I_inv_other * rCrossT_other;
            denominatorT += 1f / contact.CV_other_collsion_rigidbody.mass + 
                            Vector3.Dot(Vector3.Cross(angularFactorT_other, r_other), vertice_velocity_tangent);
        }
        
        float jt = -vertice_velocity_tangent.magnitude / denominatorT;
        float effectiveMu = contact.CV_other_collsion_rigidbody != null ? 
            (mu + contact.CV_other_collsion_rigidbody.mu) * 0.5f : mu;
        
        // Coulomb friction cone
        jt = Mathf.Clamp(jt, -effectiveMu * j, effectiveMu * j);
        Vector3 frictionImpulse = jt * vertice_velocity_tangent;
        
        m_core_sim_state_linear_velocity_current += frictionImpulse / mass;
        
        Debug.Log($"Applied friction impulse to BodyName:{gameObject.name}, Impulse: {frictionImpulse}, New Velocity: {m_core_sim_state_linear_velocity_current}");
        
        m_core_sim_state_angular_velocity_current += I_inv_self * Vector3.Cross(vertice_force_arm_self_side, frictionImpulse);
        
        if (contact.CV_other_collsion_rigidbody != null)
        {
            Vector3 r_other = contact.CV_position_world - contact.CV_other_collsion_rigidbody.m_core_sim_state_position;
            contact.CV_other_collsion_rigidbody.m_core_sim_state_linear_velocity_current -= frictionImpulse / contact.CV_other_collsion_rigidbody.mass;
            contact.CV_other_collsion_rigidbody.m_core_sim_state_angular_velocity_current -= contact.CV_other_collsion_rigidbody.GetWorldInertiaInverse() * 
                                                    Vector3.Cross(r_other, frictionImpulse);
        }
    }

}