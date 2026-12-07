# :robot: Robot Library

RobotLibrary is a C++ package for modeling, trajectory generation, and control of robots. The current release supports:

- Velocity control of serial link robots (joint and Cartesian space),
- Torque control of serial link robots (joint and Cartesian space),
- Feedback control of mobile robots, and
- Model predictive control of mobile robots.

#### :sparkles: Features:

- _Everything_ is contained in _one_ library: modeling, control, and trajectory generation.
- Minimal dependencies: all you need is [Eigen](https://eigen.tuxfamily.org). The QP solver is fetched automatically.
- Install only what you need: serial link robots, mobile robots, or both.
- Optimisation-based control: a built-in QP solver enforces joint limits, singularity avoidance, and redundancy resolution as hard constraints.
- Model predictive control of mobile robots with artificial potential fields for obstacle avoidance (including moving obstacles).
- Full inverse dynamics of floating-base robots with the `KinematicTree` class.
- Modular design:
    - Build your own controllers on top of the `SerialLinkBase` or `UnicycleBase` classes, or make one entirely from scratch with the `Model` classes.
    - Use the trajectory generators for your own controller - or don't! You can make your own.
- Plain C++, so it drops straight into ROS2 nodes without depending on ROS.
- All you need is a [URDF](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/URDF/URDF-Main.html) to get started :sunglasses:

> [!TIP]
> To see RobotLibrary in action, check out the ROS2 packages for [velocity control](https://github.com/woolfrey/control_serial_link_velocity) and [torque control](https://github.com/woolfrey/control_serial_link_torque) of robot arms, or see [where it's been used](#microscope-where-its-been-used) for more.

#### :compass: Navigation:

- [Sections of the Library](#classical_building-sections-of-the-library)
- [Installation](#floppy_disk-installation)
    - [Requirements](#requirements)
    - [Installing Eigen](#installing-eigen)
    - [Installing RobotLibrary](#installing-robotlibrary)
- [Using Robot Library](#rocket-using-robot-library)
    - [In Another Project](#in-another-project)
- [Where It's Been Used](#microscope-where-its-been-used)
    - [Publications](#publications)
    - [Projects](#projects)
- [Contributing](#handshake-contributing)
- [Citing this Repository](#bookmark_tabs-citing-this-repository)
- [License](#scroll-license)

## :classical_building: Sections of the Library

- [Control](Control/README.md): Classes for real-time, feedback control.
- [Math](Math/README.md): Supporting functions & classes for other parts of the library.
- [Model](Model/README.md): Classes for computing the kinematics & dynamics of rigid-body structures.
- [Trajectory](Trajectory/README.md): Classes for generating paths through space & time.

Below is a simplified diagram of how the sub-libraries interact:

```mermaid
    graph TD
    
    %% Definitions
    A[Math]
    B[Model]
    C[Trajectory]
    D[Control]
    E[Robot]
    
    %% Relationships
    A ---> |Algorithms| C
    A ---> |Algorithms| D
    B ---> |Kinematics <br> & Dynamics| D
    C ---> |Reference <br> State| D
    D ---> |Commands| E
```

[:top: Back to Top.](#robot-robot-library)

## :floppy_disk: Installation

### Requirements:

- CMake 3.14 or higher
- C++17 or higher 
- Eigen3 v3.4 or higher

### Installing Eigen:

> [!NOTE]
> You need to manually install Eigen 3.4 if you're using Ubuntu 20.04.

#### Ubuntu 20.04

1. First ensure prerequisites are installed:
   ```
   sudo apt update
   ```
   ```
   sudo apt install -y build-essential cmake git
   ```
    
2. Download version 3.4 directly (or from the webpage):
   ```
   wget https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
   ```

3. Extract the downloaded file:
   ```
   tar -xvf eigen-3.4.0.tar.gz
   ```
   ```
   cd eigen-3.4.0
   ```
    
4. Build and install:
   ```
   mkdir build && cd build
   ```
   ```
   cmake ../
   ```
   ```
   sudo make install
   ```

#### Ubuntu 22.04 & Later

Eigen 3.4 is automatically installed on later versions of Ubuntu. In the command line you can run:

```
sudo apt install libeigen3-dev
```

### Installing RobotLibrary:

> [!NOTE]
> RobotLibrary supports two different types of robot models: serial link robots, and mobile (differential drive / unicycle model) robots. You can therefore choose to install only the necessary parts of the library depending on your use case.

1. Clone this repository in to your working directory:
   ```
   git clone https://github.com/Woolfrey/software_robot_library.git
   ```

2. Navigate in to the folder:
   ```
   cd ~/<your_working_directory>/software_robot_library
   ```

3. Create a build directory and navigate in to it:
   ```
   mkdir build && cd build
   ```

4. Configure the build. Choose one of the following:

   **Full build** (default):
   ```
   cmake ..
   ```

   **Serial link** only:
   ```
   cmake .. -DROBOT_LIBRARY_BUILD=SerialLink
   ```

   **Mobile robot** only:
   ```
   cmake .. -DROBOT_LIBRARY_BUILD=MobileRobot
   ```

   > [!NOTE]
   > If `QPSolver.h` isn't already in `Math/include/Math/`, CMake downloads it from
   > [software_simple_qp](https://github.com/Woolfrey/software_simple_qp), so you need an internet connection the first time.

5. Compile and install:
   ```
   make -j$(nproc)
   sudo make install
   ```

You should now be able to include the parts of the library you built in your C++ files.

[:top: Back to Top.](#robot-robot-library)

## :rocket: Using Robot Library

### In Another Project:

When using `RobotLibrary` classes in another project, it is necessary to link both `Eigen` and `RobotLibrary` when compiling executables. For example, we may want to use the `KinematicTree` class in the `example.cpp` of the following example project:

```
example_project/
├── build/
├── src/
|   └── example.cpp
└── CMakeLists.txt
```

In the `example.cpp` file we can include the `KinematicTree` header file under `RobotLibrary`:

```cpp
#include <RobotLibrary/Model/KinematicTree.h>
...
int main(int argc, char **argv)
{
     RobotLibrary::Model::KinematicTree model("path/to/robot.urdf");
}
```

Then, in the `CMakeLists.txt` file, we must:
1. Tell the compiler to find both `Eigen3` and `RobotLibrary`, and
2. Link `RobotLibrary` and `Eigen3` to the executable that uses any `RobotLibrary` classes:

```cmake
cmake_minimum_required(VERSION 3.8)
project(example)
...
find_package(Eigen3 REQUIRED)
find_package(RobotLibrary REQUIRED)
...
add_executable(example src/example.cpp)
target_link_libraries(example RobotLibrary::RobotLibrary Eigen3::Eigen)
```

Inside the `example_project/build` folder it should be possible to compile the project:

```
cmake ..
make
```

[:top: Back to Top.](#robot-robot-library)

## :microscope: Where It's Been Used

### Publications:

- J. Woolfrey, "Simultaneous Force and Motion Control in Generalised Coordinates," *under review*, 2026. [[arXiv](https://arxiv.org/abs/2610.22813)]
- J. Woolfrey, "Unifying Artificial Potential Fields and Model Predictive Control for Mobile Robots," *under review*, 2026.
- C. Cheng, T. Li, J. Woolfrey, L. Zhao, and S. Huang, "MR-MPCC: Model Predictive Contouring Control for Robotic Manipulator Tracking under Moving Reference Frames," in *Proc. IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)*, 2026, pp. 11786–11793. [[arXiv](https://arxiv.org/abs/2610.21292)]

### Projects:

- [Serial Link Action Server](https://github.com/Woolfrey/server_serial_link): ROS2 action servers for control of serial link robots.
- [Serial Link Velocity Control](https://github.com/Woolfrey/control_serial_link_velocity): A ROS2 package for controlling the joint or Cartesian velocity of serial link robots.
- [Serial Link Impedance Control](https://github.com/Woolfrey/control_serial_link_impedance): A ROS2 package for controlling the joint or Cartesian impedance of serial link robots.

> [!TIP]
> Used RobotLibrary in your own work? Open a pull request to add it here!

[:top: Back to Top.](#robot-robot-library)

## :handshake: Contributing

Contributions to this repository are welcome! Feel free to:
1. Fork the repository,
2. Implement your changes / improvements, then
3. Issue a pull request.

If you're looking for ideas, you can always check the [Issues tab](https://github.com/Woolfrey/software_robot_library/issues) for those with :raising_hand: [OPEN]. These are things I'd like to implement, but don't have time for. It'd be much appreciated, and you'll be tagged as a contributor :sunglasses:

[:top: Back to Top.](#robot-robot-library)

## :bookmark_tabs: Citing this Repository

If you find this code useful, spread the word by acknowledging it. Click on `Cite this repository` under the **About** section in the top-right corner of this page :arrow_upper_right:.

Here's a BibTeX reference:
```
@misc{woolfrey_robotlibrary_2026,
  author       = {Woolfrey, Jon},
  title        = {RobotLibrary},
  howpublished = {\url{https://github.com/Woolfrey/software_robot_library}},
  note         = {Version 3.0.0},
  year         = {2026},
  month        = {dec},
  day          = {08},
  orcid        = {0000-0001-5926-5669}
}
```
Here's the automatically generated APA format:
```
Woolfrey, J. (2026). Robot Library (Version 3.0.0). Retrieved from https://github.com/Woolfrey/software_robot_library
```

[:top: Back to Top.](#robot-robot-library)

## :scroll: License

This project is licensed under an **Open Source / Commercial Use License (OSCL)**. You are free to use, modify, and (re)distribute this software at no cost under the following conditions:

- You may incorporate this software into your own project, as long as your project also remains free and open source.
- You may use this software in a closed-source, proprietary, or commercial product or service, _but_ you must obtain a commercial license. Please contact [jonathan.woolfrey@gmail.com](mailto:jonathan.woolfrey@gmail.com) to discuss licensing terms and royalties.

This license is designed to encourage open collaboration — but if you profit, then so must I (if only a little :pinching_hand:). See the full [LICENSE](./LICENSE) for complete terms.

[:top: Back to Top.](#robot-robot-library)
