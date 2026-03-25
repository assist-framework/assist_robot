<p>This page is generated automatically.</p><p>Here you can find all the components listed in the factory for the plugin <strong>assist_robot</strong>.</p>

 + Data<\ref DataDataassistrobotmeshesMRV1ARobotMesh>

 + Data<\ref DataDataassistrobotRobotJoints>

 + Data<\ref DataDataassistrobotmeshesUR3ERobotMesh>

 + Data<\ref DataDataassistrobotmodelsIIWARobotModel>

 + Data<\ref DataDataassistrobottransformRobotTransform>

 + Data<\ref DataDataassistrobotmeshesUR3ERobotNeedleHolderMesh>

 + Data<\ref DataDataassistrobotmeshesIIWARobotMesh>

 + Data<\ref DataDataassistrobotmodelsMRV1ARobotModel>

 + Data<\ref DataDataassistrobotmodelsUR3ERobotModel>

 + Data<\ref DataDataassistrobotmodelsUR3E_1_RobotModel>

 + \ref ComponentassistrobotmeshesRobotDrawer

 + \ref ComponentassistrobotinterpolationPoseInterpolation

 + \ref ComponentassistrobotinterpolationTrajectoryInterpolation

 + \ref ComponentassistrobotinterpolationJointInterpolation

 + \ref ComponentassistrobotkinematicsDirectModel

 + \ref ComponentassistrobotkinematicsInverseDirectRobot

 + \ref ComponentassistrobotdriverVirtualDriver

 + \ref ComponentassistrobotmeshesObjRobotMesh

 + \ref ComponentassistrobotkinematicsInverseIterativeRobot

 + \ref ComponentassistrobotmeshesGenericRobotMesh

 + \ref ComponentassistrobottransformConverter

 + \ref ComponentassistrobottransformRobotToWorld

 + \ref ComponentassistrobottransformWorldToRobot


\defgroup Component Component


\defgroup Componentassist assist
\ingroup Component


\defgroup Componentassistrobot robot
\ingroup Componentassist


\defgroup Componentassistrobotdriver assist::robot::driver
\ingroup Componentassistrobot


\defgroup ComponentassistrobotdriverVirtualDriver VirtualDriver
\ingroup Componentassistrobotdriver
<h2>Description:</h2>
<p>* The `VirtualDriver` node provides a software-only robot driver that mirrors
     target joint or pose commands into current joint and end-effector pose outputs.
     It contains two local tasks: `joint_update` reacts to modifications of the
     target joint input and validates by copying targets to current joints and
     computing the forward kinematics; `pose_update` is prepared to respond to
     pose updates (original code preserved but commented). This virtual driver is
     useful for simulation, testing, or feeding downstream consumers with the
     robot state derived from commanded targets. </p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul><h3>Input Links:</h3><ul><li><strong>targetJoints</strong>: Target joint values for the virtual driver</li><li><strong>targetPose</strong>: Target end-effector pose for the virtual driver</li><li><strong>robot</strong>: Robot model used for kinematics</li></ul><h3>Output Links:</h3><ul></ul><h3>InOutput Links:</h3><ul></ul><h2>Data List Input:</h2><ul></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Tasks</strong></summary>
<div style='margin-left: 1em'>
<ul><li> <strong>joint_update</strong>: Update joints from targetJoints<ul><li><strong>Requirements:</strong><ul><li><em>TaskRequirement_Connected</em>: {<strong>[targetJoints robot ]</strong>}</li></ul></li></ul><ul><li><strong>Input:</strong><ul><li><em>TaskInput_OnModification</em>: {<strong>[]</strong>}</li><li><em>TaskInput_OnTaskValidation</em>: {<strong>TaskInput_OnTaskValidation</strong>}</li></ul></li></ul></li><li> <strong>pose_update</strong>: Update joints from targetJoints<ul><li><strong>Requirements:</strong><ul><li><em>TaskRequirement_Connected</em>: {<strong>[targetPose robot ]</strong>}</li></ul></li></ul><ul><li><strong>Input:</strong><ul><li><em>TaskInput_OnModification</em>: {<strong>[]</strong>}</li><li><em>TaskInput_OnTaskValidation</em>: {<strong>TaskInput_OnTaskValidation</strong>}</li></ul></li></ul></li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>targetJoints</b> : Target joint values for the virtual driver</li>
<li><b>targetPose</b> : Target end-effector pose for the virtual driver</li>
<li><b>robot</b> : Robot model used for kinematics</li>
<li><b>currentJoints</b> : Current joint values of the virtual driver</li>
<li><b>currentPos</b> : Current end-effector pose of the virtual driver</li>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>get_inoutput(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an inoutput link</li>
<li><b>get_input(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an input link</li>
<li><b>get_output(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
<li><b>get_param(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get  a pointer to a parameter of the task</li>
<li><b>print_tasks(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
</ul>
</details>


\defgroup Componentassistrobotinterpolation assist::robot::interpolation
\ingroup Componentassistrobot


\defgroup ComponentassistrobotinterpolationJointInterpolation JointInterpolation
\ingroup Componentassistrobotinterpolation
<h2>Description:</h2>
<p>* The `JointInterpolation` component performs smooth interpolation between the current
     * and target joint configurations of a robotic manipulator. It computes incremental
     * joint displacements per scheduler tick, respecting joint limits, and optionally
     * scales the motion across all joints. The resulting interpolated joint positions
     * are output for downstream processing in the task graph.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li><li><strong>radPerTicks</strong> (<em>double</em>): Norm of the dq made for each tick</li><li><strong>impactAllJoints</strong> (<em>bool</em>): Impact all joints flag</li></ul><h3>Input Links:</h3><ul><li><strong>currJoints</strong>: Current joint positions</li><li><strong>targetJoints</strong>: Target joint positions</li><li><strong>model</strong>: Robot model reference</li></ul><h3>Output Links:</h3><ul></ul><h3>InOutput Links:</h3><ul></ul><h2>Data List Input:</h2><ul></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Tasks</strong></summary>
<div style='margin-left: 1em'>
<ul><li> <strong></strong>: * The `JointInterpolation` component performs smooth interpolation between the current
     * and target joint configurations of a robotic manipulator. It computes incremental
     * joint displacements per scheduler tick, respecting joint limits, and optionally
     * scales the motion across all joints. The resulting interpolated joint positions
     * are output for downstream processing in the task graph.<ul><li><strong>Requirements:</strong><ul><li><em>TaskRequirement_Connected</em>: {<strong>[currJoints targetJoints model ]</strong>}</li></ul></li></ul><ul><li><strong>Input:</strong><ul><li><em>TaskInput_OnAnySignal</em>: {<strong>Input signal executing on OnAnySignal</strong>}</li><li><em>TaskInput_OnTaskValidation</em>: {<strong>TaskInput_OnTaskValidation</strong>}</li></ul></li></ul></li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>currJoints</b> : Current joint positions</li>
<li><b>targetJoints</b> : Target joint positions</li>
<li><b>model</b> : Robot model reference</li>
<li><b>interpolatedJoints</b> : Interpolated joint positions</li>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
<li><b>radPerTicks</b> : Norm of the dq made for each tick</li>
<li><b>impactAllJoints</b> : Impact all joints flag</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>get_inoutput(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an inoutput link</li>
<li><b>get_input(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an input link</li>
<li><b>get_output(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
<li><b>get_param(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get  a pointer to a parameter of the task</li>
<li><b>print_tasks(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
</ul>
</details>


\defgroup ComponentassistrobotinterpolationPoseInterpolation PoseInterpolation
\ingroup Componentassistrobotinterpolation
<h2>Description:</h2>
<p>* The `PoseInterpolation` node smoothly interpolates between the robot’s current pose and a target pose.
   * It computes linear and angular velocities based on user-defined meters/second and radians/second rates,
   * producing intermediate poses at each scheduler tick. This ensures smooth, time-based motion toward the
   * target pose, with consistent speed control for both translation and rotation.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li><li><strong>mPerS</strong> (<em>double</em>): Linear interpolation speed in meters per second</li><li><strong>radPerS</strong> (<em>double</em>): Angular interpolation speed in radians per second</li></ul><h3>Input Links:</h3><ul><li><strong>targetPose</strong>: Desired target pose</li><li><strong>currPos</strong>: Current robot pose used for interpolation</li></ul><h3>Output Links:</h3><ul><li><strong>interpolatedPose</strong>: Interpolated pose applied to the robot</li></ul><h3>InOutput Links:</h3><ul></ul><h2>Data List Input:</h2><ul></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Tasks</strong></summary>
<div style='margin-left: 1em'>
<ul><li> <strong></strong>: * The `PoseInterpolation` node smoothly interpolates between the robot’s current pose and a target pose.
   * It computes linear and angular velocities based on user-defined meters/second and radians/second rates,
   * producing intermediate poses at each scheduler tick. This ensures smooth, time-based motion toward the
   * target pose, with consistent speed control for both translation and rotation.<ul><li><strong>Requirements:</strong><ul><li><em>TaskRequirement_Connected</em>: {<strong>[targetPose currPos interpolatedPose ]</strong>}</li></ul></li></ul><ul><li><strong>Input:</strong><ul><li><em>TaskInput_OnAnySignal</em>: {<strong>Input signal executing on OnAnySignal</strong>}</li><li><em>TaskInput_OnTaskValidation</em>: {<strong>TaskInput_OnTaskValidation</strong>}</li></ul></li></ul></li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>targetPose</b> : Desired target pose</li>
<li><b>currPos</b> : Current robot pose used for interpolation</li>
<li><b>interpolatedPose</b> : Interpolated pose applied to the robot</li>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
<li><b>mPerS</b> : Linear interpolation speed in meters per second</li>
<li><b>radPerS</b> : Angular interpolation speed in radians per second</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>get_inoutput(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an inoutput link</li>
<li><b>get_input(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an input link</li>
<li><b>get_output(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
<li><b>get_param(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get  a pointer to a parameter of the task</li>
<li><b>print_tasks(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
</ul>
</details>


\defgroup ComponentassistrobotinterpolationTrajectoryInterpolation TrajectoryInterpolation
\ingroup Componentassistrobotinterpolation
<h2>Description:</h2>
<p>* The `TrajectoryInterpolation` task iterates through a provided trajectory (a vector of Rigid3d poses)
     * and outputs an interpolated/current pose at each scheduler tick. It supports an optional
     * back-and-forth mode that reverses traversal at the ends of the trajectory. The node requires
     * the trajectory input and the interpolated pose output to be connected and reacts to scheduler
     * signals and task validation events. </p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li><li><strong>goBackAndForth</strong> (<em>bool</em>): If true, the needle will go back and forth along the trajectory</li></ul><h3>Input Links:</h3><ul><li><strong>trajectory</strong>: Target trajectory</li></ul><h3>Output Links:</h3><ul><li><strong>interpolatedPose</strong>: Current pose interpolated along the trajectory</li></ul><h3>InOutput Links:</h3><ul></ul><h2>Data List Input:</h2><ul></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Tasks</strong></summary>
<div style='margin-left: 1em'>
<ul><li> <strong></strong>: * The `TrajectoryInterpolation` task iterates through a provided trajectory (a vector of Rigid3d poses)
     * and outputs an interpolated/current pose at each scheduler tick. It supports an optional
     * back-and-forth mode that reverses traversal at the ends of the trajectory. The node requires
     * the trajectory input and the interpolated pose output to be connected and reacts to scheduler
     * signals and task validation events. <ul><li><strong>Requirements:</strong><ul><li><em>TaskRequirement_Connected</em>: {<strong>[trajectory interpolatedPose ]</strong>}</li></ul></li></ul><ul><li><strong>Input:</strong><ul><li><em>TaskInput_OnAnySignal</em>: {<strong>Input signal executing on OnAnySignal</strong>}</li><li><em>TaskInput_OnTaskValidation</em>: {<strong>TaskInput_OnTaskValidation</strong>}</li></ul></li></ul></li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>trajectory</b> : Target trajectory</li>
<li><b>interpolatedPose</b> : Current pose interpolated along the trajectory</li>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
<li><b>goBackAndForth</b> : If true, the needle will go back and forth along the trajectory</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>get_inoutput(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an inoutput link</li>
<li><b>get_input(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an input link</li>
<li><b>get_output(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
<li><b>get_param(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get  a pointer to a parameter of the task</li>
<li><b>print_tasks(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
</ul>
</details>


\defgroup Componentassistrobotkinematics assist::robot::kinematics
\ingroup Componentassistrobot


\defgroup ComponentassistrobotkinematicsDirectModel DirectModel
\ingroup Componentassistrobotkinematics
<h2>Description:</h2>
<p>* The `DirectModel` component computes the forward kinematics of a robotic manipulator.
     * It takes the current joint positions and the robot model as inputs, calculates the
     * resulting end-effector pose, normalizes the orientation, and outputs the pose for
     * downstream processing within the task graph.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul><h3>Input Links:</h3><ul><li><strong>joints</strong>: Input joint positions</li><li><strong>robot</strong>: Reference robot model</li></ul><h3>Output Links:</h3><ul><li><strong>eefPose</strong>: Output end-effector pose</li></ul><h3>InOutput Links:</h3><ul></ul><h2>Data List Input:</h2><ul></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Tasks</strong></summary>
<div style='margin-left: 1em'>
<ul><li> <strong></strong>: * The `DirectModel` component computes the forward kinematics of a robotic manipulator.
     * It takes the current joint positions and the robot model as inputs, calculates the
     * resulting end-effector pose, normalizes the orientation, and outputs the pose for
     * downstream processing within the task graph.<ul><li><strong>Requirements:</strong><ul><li><em>TaskRequirement_Connected</em>: {<strong>[joints robot eefPose ]</strong>}</li></ul></li></ul><ul><li><strong>Input:</strong><ul><li><em>TaskInput_OnModification</em>: {<strong>[]</strong>}</li><li><em>TaskInput_OnTaskValidation</em>: {<strong>TaskInput_OnTaskValidation</strong>}</li></ul></li></ul></li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>eefPose</b> : Output end-effector pose</li>
<li><b>joints</b> : Input joint positions</li>
<li><b>robot</b> : Reference robot model</li>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>get_inoutput(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an inoutput link</li>
<li><b>get_input(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an input link</li>
<li><b>get_output(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
<li><b>get_param(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get  a pointer to a parameter of the task</li>
<li><b>print_tasks(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
</ul>
</details>


\defgroup ComponentassistrobotkinematicsInverseDirectRobot InverseDirectRobot
\ingroup Componentassistrobotkinematics
<h2>Description:</h2>
<p>* The `InverseDirectRobot` component performs inverse kinematics on a robot model.
   * Whenever the target pose is modified or the task validates, it computes a joint
   * configuration that matches the desired end-effector pose. If current joints are
   * available, they are used as an initial guess; otherwise the solver starts from
   * zero. The resulting joint configuration is output for downstream processing.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul><h3>Input Links:</h3><ul><li><strong>model</strong>: Robot model used for inverse kinematics</li><li><strong>targetPos</strong>: Desired end-effector target pose</li><li><strong>currentJoints</strong>: Current robot joint configuration</li></ul><h3>Output Links:</h3><ul></ul><h3>InOutput Links:</h3><ul></ul><h2>Data List Input:</h2><ul></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Tasks</strong></summary>
<div style='margin-left: 1em'>
<ul><li> <strong></strong>: * The `InverseDirectRobot` component performs inverse kinematics on a robot model.
   * Whenever the target pose is modified or the task validates, it computes a joint
   * configuration that matches the desired end-effector pose. If current joints are
   * available, they are used as an initial guess; otherwise the solver starts from
   * zero. The resulting joint configuration is output for downstream processing.<ul><li><strong>Requirements:</strong><ul><li><em>TaskRequirement_Connected</em>: {<strong>[model targetPos ]</strong>}</li></ul></li></ul><ul><li><strong>Input:</strong><ul><li><em>TaskInput_OnModification</em>: {<strong>[]</strong>}</li><li><em>TaskInput_OnTaskValidation</em>: {<strong>TaskInput_OnTaskValidation</strong>}</li></ul></li></ul></li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>model</b> : Robot model used for inverse kinematics</li>
<li><b>targetPos</b> : Desired end-effector target pose</li>
<li><b>currentJoints</b> : Current robot joint configuration</li>
<li><b>outJoint</b> : Computed joint configuration solving IK</li>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>get_inoutput(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an inoutput link</li>
<li><b>get_input(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an input link</li>
<li><b>get_output(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
<li><b>get_param(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get  a pointer to a parameter of the task</li>
<li><b>print_tasks(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
</ul>
</details>


\defgroup ComponentassistrobotkinematicsInverseIterativeRobot InverseIterativeRobot
\ingroup Componentassistrobotkinematics
<h2>Description:</h2>
<p>* The `InverseIterativeRobot` component computes the inverse kinematics for a robotic manipulator
     * using an iterative method. It takes the desired end-effector pose and optional initial joint positions,
     * iteratively refines joint angles to reach the target pose within specified translation and rotation tolerances,
     * and outputs the resulting joint configuration. This node allows integration of inverse kinematics
     * calculations within the task graph for real-time control or planning.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li><li><strong>maxIteration</strong> (<em>unsigned int</em>): Maximum iteration count for inverse model</li><li><strong>translationError</strong> (<em>double</em>): Translation error threshold</li><li><strong>rotationError</strong> (<em>double</em>): Rotation error threshold</li><li><strong>dx</strong> (<em>double</em>): Step size for Jacobian computation</li><li><strong>targetDof</strong> (<em>std::vector<bool, std::allocator<bool> ></em>): Target DOFs selection</li><li><strong>jointDof</strong> (<em>std::vector<bool, std::allocator<bool> ></em>): Joint DOFs selection</li></ul><h3>Input Links:</h3><ul><li><strong>inJoint</strong>: Joint input for initialization</li><li><strong>model</strong>: Reference to robot model</li><li><strong>targetPos</strong>: Desired target end-effector pose</li></ul><h3>Output Links:</h3><ul></ul><h3>InOutput Links:</h3><ul></ul><h2>Data List Input:</h2><ul></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Tasks</strong></summary>
<div style='margin-left: 1em'>
<ul><li> <strong></strong>: * The `InverseIterativeRobot` component computes the inverse kinematics for a robotic manipulator
     * using an iterative method. It takes the desired end-effector pose and optional initial joint positions,
     * iteratively refines joint angles to reach the target pose within specified translation and rotation tolerances,
     * and outputs the resulting joint configuration. This node allows integration of inverse kinematics
     * calculations within the task graph for real-time control or planning.<ul><li><strong>Requirements:</strong><ul><li><em>TaskRequirement_Connected</em>: {<strong>[inJoint model targetPos ]</strong>}</li></ul></li></ul><ul><li><strong>Input:</strong><ul><li><em>TaskInput_OnTaskValidation</em>: {<strong>TaskInput_OnTaskValidation</strong>}</li><li><em>TaskInput_OnModification</em>: {<strong>[]</strong>}</li></ul></li></ul></li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>inJoint</b> : Joint input for initialization</li>
<li><b>model</b> : Reference to robot model</li>
<li><b>targetPos</b> : Desired target end-effector pose</li>
<li><b>outJoint</b> : Computed joint values for inverse kinematics</li>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
<li><b>maxIteration</b> : Maximum iteration count for inverse model</li>
<li><b>translationError</b> : Translation error threshold</li>
<li><b>rotationError</b> : Rotation error threshold</li>
<li><b>dx</b> : Step size for Jacobian computation</li>
<li><b>targetDof</b> : Target DOFs selection</li>
<li><b>jointDof</b> : Joint DOFs selection</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>get_inoutput(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an inoutput link</li>
<li><b>get_input(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an input link</li>
<li><b>get_output(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
<li><b>get_param(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get  a pointer to a parameter of the task</li>
<li><b>print_tasks(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
</ul>
</details>


\defgroup Componentassistrobotmeshes assist::robot::meshes
\ingroup Componentassistrobot


\defgroup ComponentassistrobotmeshesGenericRobotMesh GenericRobotMesh
\ingroup Componentassistrobotmeshes
<h2>Description:</h2>
<p>* The `GenericRobotMesh` component manages a collection of robot meshes associated
     * with a robot model. It exposes the meshes through the `RobotListMeshCollection`
     * interface, allowing downstream components to query mesh geometry, including
     * vertex positions and triangle indices. This enables tasks such as visualization,
     * collision detection, or other geometric computations based on the robot's mesh
     * data. The component ensures that all meshes are valid and associated with the
     * connected robot model before exposing them.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul><h3>Input Links:</h3><ul><li><strong>model</strong>: 2D image output</li></ul><h3>Output Links:</h3><ul></ul><h3>InOutput Links:</h3><ul></ul><h2>Data List Input:</h2><ul><li><strong>meshes</strong>: 2D image output</li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>model</b> : 2D image output</li>
<li><b>meshes</b> : 2D image output</li>
<li><b>collection</b> : 2D image output</li>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>get_inoutput(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an inoutput link</li>
<li><b>get_input(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an input link</li>
<li><b>get_output(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
<li><b>get_param(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get  a pointer to a parameter of the task</li>
<li><b>print_tasks(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
</ul>
</details>


\defgroup ComponentassistrobotmeshesObjRobotMesh ObjRobotMesh
\ingroup Componentassistrobotmeshes
<h2>Description:</h2>
<p>* The `ObjRobotMesh` component represents a single robot mesh loaded from an external
     * file. It provides access to the mesh through the `ObjRobotMeshData` interface,
     * allowing queries for mesh index, vertex positions, and triangle indices (though
     * currently placeholders return empty data). The component exposes parameters for
     * the mesh ID and filename, and automatically triggers reload or update events
     * when these parameters change, enabling dynamic integration into the task graph.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li><li><strong>jointid</strong> (<em>unsigned int</em>): 2D image output</li><li><strong>filename</strong> (<em>assist::core::Filename</em>): 2D image output</li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>robot</b> : 2D image output</li>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
<li><b>jointid</b> : 2D image output</li>
<li><b>filename</b> : 2D image output</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>get_inoutput(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an inoutput link</li>
<li><b>get_input(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an input link</li>
<li><b>get_output(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
<li><b>get_param(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get  a pointer to a parameter of the task</li>
<li><b>print_tasks(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
</ul>
</details>


\defgroup ComponentassistrobotmeshesRobotDrawer RobotDrawer
\ingroup Componentassistrobotmeshes
<h2>Description:</h2>
<p>* The `RobotDrawer` component manages a robot's mesh visualization.
     It maintains input links for the robot model, joint angles, meshes, and transformations.
     Mesh positions and triangle data are initialized upon task validation, updated automatically
     when joint angles or transforms change, and cleared upon task invalidation.
     Input modification events on `d_joints` and `d_transform` trigger mesh updates, ensuring
     live synchronization between robot state and visualization. *</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul><h3>Input Links:</h3><ul><li><strong>model</strong>: Input robot model</li><li><strong>joints</strong>: Input joint angles</li><li><strong>meshes</strong>: Input robot meshes</li><li><strong>transform</strong>: Transform applied to meshes</li></ul><h3>Output Links:</h3><ul></ul><h3>InOutput Links:</h3><ul></ul><h2>Data List Input:</h2><ul></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Tasks</strong></summary>
<div style='margin-left: 1em'>
<ul><li> <strong></strong>: * The `RobotDrawer` component manages a robot's mesh visualization.
     It maintains input links for the robot model, joint angles, meshes, and transformations.
     Mesh positions and triangle data are initialized upon task validation, updated automatically
     when joint angles or transforms change, and cleared upon task invalidation.
     Input modification events on `d_joints` and `d_transform` trigger mesh updates, ensuring
     live synchronization between robot state and visualization. *<ul><li><strong>Requirements:</strong><ul><li><em>TaskRequirement_Connected</em>: {<strong>[model joints meshes ]</strong>}</li></ul></li></ul><ul><li><strong>Input:</strong><ul><li><em>TaskInput_OnTaskValidation</em>: {<strong>TaskInput_OnTaskValidation</strong>}</li><li><em>TaskInput_OnTaskInvalidation</em>: {<strong>NO IMPLEMENTED</strong>}</li><li><em>TaskInput_OnModification</em>: {<strong>[]</strong>}</li></ul></li></ul></li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>model</b> : Input robot model</li>
<li><b>joints</b> : Input joint angles</li>
<li><b>meshes</b> : Input robot meshes</li>
<li><b>transform</b> : Transform applied to meshes</li>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>get_inoutput(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an inoutput link</li>
<li><b>get_input(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an input link</li>
<li><b>get_output(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
<li><b>get_param(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get  a pointer to a parameter of the task</li>
<li><b>print_tasks(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
</ul>
</details>


\defgroup Componentassistrobottransform assist::robot::transform
\ingroup Componentassistrobot


\defgroup ComponentassistrobottransformConverter Converter
\ingroup Componentassistrobottransform
<h2>Description:</h2>
<p>* The `Converter` component converts a position between millimeters and meters.
     * It accepts a pose in the input frame and a boolean parameter to select conversion.
     * Based on this flag, it outputs the scaled pose for downstream processing in the task graph.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li><li><strong>convert_mm_to_m</strong> (<em>bool</em>): Convert from millimeters to meters if true</li></ul><h3>Input Links:</h3><ul><li><strong>pos_to_convert</strong>: Pose to be converted</li></ul><h3>Output Links:</h3><ul><li><strong>pos_converted</strong>: Converted pose</li></ul><h3>InOutput Links:</h3><ul></ul><h2>Data List Input:</h2><ul></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Tasks</strong></summary>
<div style='margin-left: 1em'>
<ul><li> <strong></strong>: * The `Converter` component converts a position between millimeters and meters.
     * It accepts a pose in the input frame and a boolean parameter to select conversion.
     * Based on this flag, it outputs the scaled pose for downstream processing in the task graph.<ul><li><strong>Requirements:</strong><ul><li><em>TaskRequirement_Connected</em>: {<strong>[pos_to_convert pos_converted ]</strong>}</li></ul></li></ul><ul><li><strong>Input:</strong><ul><li><em>TaskInput_OnModification</em>: {<strong>[]</strong>}</li><li><em>TaskInput_OnTaskValidation</em>: {<strong>TaskInput_OnTaskValidation</strong>}</li></ul></li></ul></li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>pos_to_convert</b> : Pose to be converted</li>
<li><b>pos_converted</b> : Converted pose</li>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
<li><b>convert_mm_to_m</b> : Convert from millimeters to meters if true</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>get_inoutput(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an inoutput link</li>
<li><b>get_input(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an input link</li>
<li><b>get_output(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
<li><b>get_param(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get  a pointer to a parameter of the task</li>
<li><b>print_tasks(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
</ul>
</details>


\defgroup ComponentassistrobottransformRobotToWorld RobotToWorld
\ingroup Componentassistrobottransform
<h2>Description:</h2>
<p>* The `RobotToWorld` component transforms a position from the robot's local frame
     * to the world coordinate frame using a given robot-to-world transformation.
     * It takes the position in robot coordinates and the robot transform as inputs,
     * computes the world position, and outputs it for downstream tasks in the graph.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul><h3>Input Links:</h3><ul><li><strong>pos_in_robot</strong>: Position expressed in robot frame</li><li><strong>transform</strong>: Transform from robot to world frame</li></ul><h3>Output Links:</h3><ul></ul><h3>InOutput Links:</h3><ul></ul><h2>Data List Input:</h2><ul></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Tasks</strong></summary>
<div style='margin-left: 1em'>
<ul><li> <strong></strong>: * The `RobotToWorld` component transforms a position from the robot's local frame
     * to the world coordinate frame using a given robot-to-world transformation.
     * It takes the position in robot coordinates and the robot transform as inputs,
     * computes the world position, and outputs it for downstream tasks in the graph.<ul><li><strong>Requirements:</strong><ul><li><em>TaskRequirement_Connected</em>: {<strong>[pos_in_robot transform ]</strong>}</li></ul></li></ul><ul><li><strong>Input:</strong><ul><li><em>TaskInput_OnModification</em>: {<strong>[]</strong>}</li><li><em>TaskInput_OnTaskValidation</em>: {<strong>TaskInput_OnTaskValidation</strong>}</li></ul></li></ul></li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>pos_in_robot</b> : Position expressed in robot frame</li>
<li><b>transform</b> : Transform from robot to world frame</li>
<li><b>pos_in_world</b> : Position expressed in world frame</li>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>get_inoutput(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an inoutput link</li>
<li><b>get_input(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an input link</li>
<li><b>get_output(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
<li><b>get_param(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get  a pointer to a parameter of the task</li>
<li><b>print_tasks(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
</ul>
</details>


\defgroup ComponentassistrobottransformWorldToRobot WorldToRobot
\ingroup Componentassistrobottransform
<h2>Description:</h2>
<p>* The `WorldToRobot` component transforms a pose from the world coordinate frame
     * into the robot's local coordinate frame. It takes a world-frame position and
     * a transformation object, computes the inverse transformation, and outputs the
     * pose in the robot frame for downstream kinematic calculations.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul><h3>Input Links:</h3><ul><li><strong>pos_in_world</strong>: Input pose in world frame</li><li><strong>transform</strong>: Robot transformation from world to robot frame</li></ul><h3>Output Links:</h3><ul></ul><h3>InOutput Links:</h3><ul></ul><h2>Data List Input:</h2><ul></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Tasks</strong></summary>
<div style='margin-left: 1em'>
<ul><li> <strong></strong>: * The `WorldToRobot` component transforms a pose from the world coordinate frame
     * into the robot's local coordinate frame. It takes a world-frame position and
     * a transformation object, computes the inverse transformation, and outputs the
     * pose in the robot frame for downstream kinematic calculations.<ul><li><strong>Requirements:</strong><ul><li><em>TaskRequirement_Connected</em>: {<strong>[pos_in_world transform ]</strong>}</li></ul></li></ul><ul><li><strong>Input:</strong><ul><li><em>TaskInput_OnModification</em>: {<strong>[]</strong>}</li><li><em>TaskInput_OnTaskValidation</em>: {<strong>TaskInput_OnTaskValidation</strong>}</li></ul></li></ul></li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>pos_in_world</b> : Input pose in world frame</li>
<li><b>transform</b> : Robot transformation from world to robot frame</li>
<li><b>pos_in_robot</b> : Output pose in robot frame</li>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>get_inoutput(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an inoutput link</li>
<li><b>get_input(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an input link</li>
<li><b>get_output(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
<li><b>get_param(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get  a pointer to a parameter of the task</li>
<li><b>print_tasks(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get a pointer to an output link</li>
</ul>
</details>


\defgroup Data Data


\defgroup DataDataassistrobotRobotJoints Data<assist::robot::RobotJoints>
\ingroup Data
<h2>Description:</h2>
<p>* The `RobotJoints` class is a specialized container for representing a
     * robot's joint configuration, inheriting from `Eigen::VectorXd`. It provides
     * convenient initialization from an Eigen vector, as well as input/output
     * streaming operators for reading from and writing to text streams. This allows
     * joint configurations to be easily serialized, deserialized, and used within
     * numerical computations and robotic control algorithms.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>connect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>disconnect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>get_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>print(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>set_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
</ul>
</details>


\defgroup DataDataassistrobotmeshesIIWARobotMesh Data<assist::robot::meshes::IIWARobotMesh>
\ingroup Data
<h2>Description:</h2>
<p>* `IIWARobotMesh` provides access to the geometric mesh of the IIWA robot.
     * It exposes the number of meshes, vertex positions, and triangle indices
     * for each mesh, allowing for visualization, collision checking, and
     * simulation purposes.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>connect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>disconnect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>get_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>print(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>set_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
</ul>
</details>


\defgroup DataDataassistrobotmeshesMRV1ARobotMesh Data<assist::robot::meshes::MRV1ARobotMesh>
\ingroup Data
<h2>Description:</h2>
<p>* `MRV1ARobotMesh` provides the 3D mesh data of the MRV1A robot,
     * implementing `RobotMeshCollection` to access vertex positions,
     * triangle indices, and the number of meshes for visualization
     * or simulation purposes.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>connect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>disconnect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>get_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>print(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>set_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
</ul>
</details>


\defgroup DataDataassistrobotmeshesUR3ERobotMesh Data<assist::robot::meshes::UR3ERobotMesh>
\ingroup Data
<h2>Description:</h2>
<p>* `UR3ERobotMesh` provides access to the geometric mesh of the UR3E robot.
     * It exposes the number of meshes, vertex positions, and triangle indices
     * for each mesh, enabling visualization, collision checking, or simulation
     * tasks.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>connect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>disconnect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>get_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>print(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>set_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
</ul>
</details>


\defgroup DataDataassistrobotmeshesUR3ERobotNeedleHolderMesh Data<assist::robot::meshes::UR3ERobotNeedleHolderMesh>
\ingroup Data
<h2>Description:</h2>
<p>* `UR3ERobotNeedleHolderMesh` provides the 3D mesh of the UR3E's
     * needle holder. Implements `RobotMeshCollection` to access
     * vertex positions, triangle indices, and mesh count for
     * visualization and simulation.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>connect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>disconnect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>get_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>print(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>set_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
</ul>
</details>


\defgroup DataDataassistrobotmodelsIIWARobotModel Data<assist::robot::models::IIWARobotModel>
\ingroup Data
<h2>Description:</h2>
<p>* The `IIWARobotModel` class represents the KUKA IIWA robotic manipulator
     * within the framework. It is based on the `IIWAModel` struct, which defines
     * the kinematic parameters of the robot including the number of joints (7),
     * Denavit-Hartenberg parameters (`theta`, `alpha`, `offset`, `length`), and
     * joint limits (`minValues` and `maxValues`). This model provides a compile-time
     * representation of the robot's geometry and joint constraints, and is used for
     * forward and inverse kinematics computations, motion planning, and validation
     * of joint configurations in robotic applications.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>connect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>disconnect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>get_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>print(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>set_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
</ul>
</details>


\defgroup DataDataassistrobotmodelsMRV1ARobotModel Data<assist::robot::models::MRV1ARobotModel>
\ingroup Data
<h2>Description:</h2>
<p>* `MRV1ARobotModel` implements the inverse kinematics of the MRV1A robot.
     * Given a target end-effector pose (`Rigid`), it computes the corresponding
     * joint angles while handling geometric constraints and avoiding invalid
     * configurations. The resulting joint positions are output for motion
     * planning or control.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>connect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>disconnect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>get_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>print(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>set_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
</ul>
</details>


\defgroup DataDataassistrobotmodelsUR3ERobotModel Data<assist::robot::models::UR3ERobotModel>
\ingroup Data
<h2>Description:</h2>
<p>* The `UR3ERobotModel` component implements the inverse kinematics for a UR3E
     * robotic manipulator. Given a desired end-effector pose (`Rigid`), it computes
     * the corresponding joint angles (`RobotJoints`) by evaluating multiple IK
     * solutions. The algorithm considers different configurations of the arm (elbow
     * up/down, wrist orientation) and applies joint limits as well as a floor plane
     * constraint. Among all valid solutions, the one minimizing deviation from a
     * previous joint configuration is selected. This allows for smooth and feasible
     * motion planning in real-time control tasks.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>connect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>disconnect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>get_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>print(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>set_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
</ul>
</details>


\defgroup DataDataassistrobotmodelsUR3E_1_RobotModel Data<assist::robot::models::UR3E_1_RobotModel>
\ingroup Data
<h2>Description:</h2>
<p>* The `UR3E_1_RobotModel` class represents the UR3E robotic manipulator
     * and provides an implementation of the inverse kinematics model for the robot.
     * Given a desired end-effector pose (`Rigid`), the `inverseModel` method computes
     * feasible joint configurations (`RobotJoints`) that achieve the target pose,
     * respecting kinematic constraints and joint limits.
     *
     * Multiple inverse kinematics solutions are computed for different arm configurations
     * (elbow up/down, wrist orientations), and the solution closest to the previous
     * joint configuration is selected. Additionally, solutions that violate a defined
     * workspace plane are filtered out to prevent collisions or invalid poses.
     *
     * This model is designed for real-time control, motion planning, and simulation
     * of the UR3E robot in various robotics frameworks.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>connect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>disconnect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>get_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>print(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>set_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
</ul>
</details>


\defgroup DataDataassistrobottransformRobotTransform Data<assist::robot::transform::RobotTransform>
\ingroup Data
<h2>Description:</h2>
<p>* The `RobotTransform` class represents a 4x4 homogeneous transformation matrix,
     * used for encoding both rotation and translation in 3D space. It provides
     * constructors from another matrix or a `Rigid3d` pose, and supports operations
     * such as multiplication with `Rigid3d` objects, inverse transformations, and
     * application of additional transformations. The class also allows setting and
     * retrieving position, orientation, and scale components, transforming points,
     * and streaming the matrix to and from text streams. This is essential for
     * robotic kinematics, coordinate frame conversions, and spatial computations.</p>
<hr/>
<details open>
<summary><strong><h3>Parameters & Links</h3></strong></summary>
<div style='margin-left: 1em'>
<h3>Parameters:</h3><ul><li><strong>name</strong> (<em>assist::core::BaseNode::NodeNameParam</em>): Name of the component</li><li><strong>printLog</strong> (<em>bool</em>): Print the log of the component on terminal</li></ul></div>
</details>
<hr/>
<details open>
<summary><strong>Python Binding</strong></summary>
<p><strong>Attributes</strong></p>
<ul>
<li><b>name</b> : Name of the component</li>
<li><b>printLog</b> : Print the log of the component on terminal</li>
</ul>
<p><strong>Methods</strong></p>
<ul>
<li><b>connect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>disconnect(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Connect to a node</li>
<li><b>get_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>print(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
<li><b>set_value_str(ARGS...) </b> : from <i>assist_pylib_core</i><br>
 Get an object from the graph</li>
</ul>
</details>


