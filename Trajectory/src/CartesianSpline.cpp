/**
 * @file    CartesianSpline.cpp
 * @author  Jon Woolfrey
 * @email   jonathan.woolfrey@gmail.com
 * @date    July 2025
 * @version 1.2.0
 * @brief   A class that defines trajectories for position & orientation in 3D space.
 * 
 * @details This class generates trajectories for position & orientation by using a spline to
 *          interpolate over a series of poses.
 * 
 * @copyright (c) 2025 Jon Woolfrey
 *
 * @license   OSCL - Free for non-commercial open-source use only.
 *            Commercial use requires a license.
 * 
 * @see https://github.com/Woolfrey/software_robot_library for more information.
 */
 
#include <Trajectory/CartesianSpline.h>

namespace RobotLibrary { namespace Trajectory {

  //////////////////////////////////////////////////////////////////////////////////////////////////// 
 //                              Constructor for cubic splines                                     //
////////////////////////////////////////////////////////////////////////////////////////////////////
CartesianSpline::CartesianSpline(const std::vector<RobotLibrary::Model::Pose> &poses,
                                 const std::vector<double> &times,
                                 const Eigen::Vector<double,6> &startTwist)
{
    if(poses.size() < 2)
    {
        throw std::invalid_argument("[ERROR] [CARTESIAN SPLINE] Constructor: "
                                    "A minimum number of 2 poses is required to create a trajectory.");
    }
    else if(poses.size() != times.size())
    {
        throw std::invalid_argument("[ERROR] [CARTESIAN SPLINE] Constructor: "
                                    "Dimensions of arguments do not match. "
                                    "There were " + std::to_string(poses.size()) + " poses, but "
                                    + std::to_string(times.size()) + " times.");
    }
    
    // Convert the orientation from a quaternion to a rotation vector, keeping consecutive vectors continuous
    std::vector<Eigen::VectorXd> positions(poses.size());                                           // NOTE: The SplineTrajectory class expects a Dynamic size vector
    for(int i = 0; i < positions.size(); i++)
    {
        positions[i].resize(6);                                                                     // 3 for position, 3 for orientation

        positions[i].head(3) = poses[i].translation();                                              // First part is just the translation

        Eigen::Quaterniond quaternion = poses[i].quaternion().normalized();

        if (quaternion.w() < 0.0) quaternion.coeffs() *= -1.0;                                      // Angle in [0, π]

        double angle = 2.0 * std::atan2(quaternion.vec().norm(), quaternion.w());                   // More accurate than acos near 0 and π

        Eigen::Vector3d axis;
        if (angle < 1e-06)
        {
            if (i == 0 or positions[i-1].tail(3).norm() < 1e-06) { positions[i].tail(3).setZero(); continue; }
            axis = positions[i-1].tail(3).normalized();                                             // Any axis works for zero rotation; use the previous one
        }
        else axis = quaternion.vec().normalized();

        if (i > 0)                                                                                  // Pick (angle + 2πn)*axis closest to the previous rotation vector
        {
            double n = std::round((axis.dot(positions[i-1].tail(3)) - angle) / (2.0 * M_PI));
            angle += 2.0 * M_PI * n;
        }

        positions[i].tail(3) = angle * axis;
    }
    
    this->_spline = SplineTrajectory(positions,times,startTwist);                                   // Generates a cubic spline. Velocities automatically calculated.  
}

  ////////////////////////////////////////////////////////////////////////////////////////////////////
 //                            Get the desired state for the given time                            //
////////////////////////////////////////////////////////////////////////////////////////////////////
RobotLibrary::Trajectory::CartesianState
CartesianSpline::query_state(const double &time)
{
    RobotLibrary::Trajectory::State state = this->_spline.query_state(time);                        // Get the state as a 6x1 vector over real numbers
    
    // Now we need to convert the "position" vector to a pose

    double angle = state.position.tail(3).norm();                                                   // Norm of the angle * saxis component

    RobotLibrary::Model::Pose pose;                                                                 // We need to compute this

    if (angle < 1e-04) pose = RobotLibrary::Model::Pose(state.position.head(3),
                                                        Eigen::Quaterniond(1,0,0,0));               // Assume zero rotation
    else
    {
      Eigen::Vector<double,3> axis = state.position.tail(3).normalized();                           // Ensure magnitude of 1 
      
      pose = RobotLibrary::Model::Pose(state.position.head(3), 
                                       Eigen::Quaterniond(cos(0.5*angle),
                                                          sin(0.5*angle)*axis(0),
                                                          sin(0.5*angle)*axis(1),
                                                          sin(0.5*angle)*axis(2)));
    }

    RobotLibrary::Trajectory::CartesianState returnValue = {pose, state.velocity, state.acceleration};   // Put them together in data structur
    
    return returnValue;
}

} } // namespace
