#include "../geometry/Kinematics.h"

void Kinematics::compute_InverseKinematics(
    const PlatformGeometry& geom, // input
    const Pose6DoF& pose,         // input
    std::array<real_t, 6>& leg_lengths,//output
    std::array<std::array<real_t, 3>, 6>& actuators_unit_vector,//output
    std::array<std::array<real_t, 3>, 6>& jointCoordinates_Platform_World) //output

{

    // Compute once — reused for all 6 legs
    std::array<std::array<real_t, 3>, 3> rotation_matrix;
    compute_rotation_matrix(pose.roll, pose.pitch, pose.yaw, rotation_matrix);

    for (int i = 0; i < 6; i++)
    {
        std::array<real_t, 3> temp;
        jointCoordinates_Platform_World[i] = mat3_vec3_mul(rotation_matrix, geom.jointCoordinates_Platform[i]);
        temp = vec3_add({ pose.x , pose.y, pose.z }, jointCoordinates_Platform_World[i]);
        temp = vec3_sub(temp, geom.jointCoordinates_Base[i]);

        leg_lengths[i] = vec3_norm(temp);


     
        const real_t inv_len = 1.0 / leg_lengths[i];
        actuators_unit_vector[i] = { temp[0] * inv_len, temp[1] * inv_len, temp[2] * inv_len };


    }

}

///

void Kinematics::compute_Jacobian(const Pose6DoF& pose,
    std::array<std::array<real_t, 3>, 6>& actuators_unit_vector,
    std::array<std::array<real_t, 3>, 6>& jointCoordinates_Platform_World,
    std::array<std::array<real_t, 6>, 6>& Jacobian)
{

    for (size_t i = 0; i < 6; i++)
    {
        std::array<real_t, 3> temp = vec3_cross(actuators_unit_vector[i],
            jointCoordinates_Platform_World[i]);

        Jacobian[i][0] = actuators_unit_vector[i][0];
        Jacobian[i][1] = actuators_unit_vector[i][1];
        Jacobian[i][2] = actuators_unit_vector[i][2];
        Jacobian[i][3] = temp[0];
        Jacobian[i][4] = temp[1];
        Jacobian[i][5] = temp[2];

    }
}