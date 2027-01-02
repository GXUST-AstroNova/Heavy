function treeInfo = build_rigid_body_tree(p)
%BUILD_RIGID_BODY_TREE Open-branch rigidBodyTree model for visualization.
%
%   treeInfo = build_rigid_body_tree(p)
%
% The tree contains the shared base prismatic joint and the two open PRR
% branches. The rigid crossbar / U-shaped end body closes the loop and is
% NOT represented by a rigidBodyTree (a tree cannot close a kinematic loop).
% Use fk_closed_chain for the actual closed-chain kinematics; this tree is
% used for visualization and for cross-checking the MDH branch FK.

robot = rigidBodyTree('DataFormat', 'column', 'MaxNumBodies', 20);

% World -> DH base frame: x0=+X (up), y0=-Z (out of page), z0=+Y (right).
Tbase = eye(4);
Tbase(1:3,1:3) = [1, 0, 0;
                  0, 0, 1;
                  0,-1, 0];
add_fixed_body(robot, 'base_frame', Tbase, robot.Base.Name);

% Shared prismatic base.
slide = rigidBody('base_slide');
j = rigidBodyJoint('q_base', 'prismatic');
j.JointAxis = [0 0 1];
setFixedTransform(j, eye(4));
slide.Joint = j;
addBody(robot, slide, 'base_frame');

joint_names = {'q_base'};
tool_names = cell(1,2);
r0_body_names = cell(1,2);
r1_body_names = cell(1,2);

for idx = 1:2
    label = p.branch_labels{idx};
    branch_root = ['branch_' label '_root'];
    Tbranch = mdh_transform(0.0, 0.0, ...
        -p.branch_sign(idx) * p.base_spacing / 2.0, 0.0);
    add_fixed_body(robot, branch_root, Tbranch, 'base_slide');

    r0_body = ['R0_' label];
    j = rigidBodyJoint(['q_R0_' label], 'revolute');
    j.JointAxis = [0 0 1];
    setFixedTransform(j, mdh_transform(pi/2, p.base_to_r0, 0.0, p.delta0(idx)));
    b = rigidBody(r0_body);
    b.Joint = j;
    addBody(robot, b, branch_root);
    joint_names{end+1} = ['q_R0_' label]; %#ok<AGROW>
    r0_body_names{idx} = r0_body;

    r1_body = ['R1_' label];
    j = rigidBodyJoint(['q_R1_' label], 'revolute');
    j.JointAxis = [0 0 1];
    setFixedTransform(j, mdh_transform(0.0, p.link1, 0.0, p.delta1(idx)));
    b = rigidBody(r1_body);
    b.Joint = j;
    addBody(robot, b, r0_body);
    joint_names{end+1} = ['q_R1_' label]; %#ok<AGROW>
    r1_body_names{idx} = r1_body;

    tool = ['tool_' label];
    add_fixed_body(robot, tool, mdh_transform(0.0, p.link2, 0.0, 0.0), r1_body);
    tool_names{idx} = tool;
end

treeInfo = struct();
treeInfo.robot = robot;
treeInfo.joint_names = joint_names;
treeInfo.tool_names = tool_names;
treeInfo.r0_body_names = r0_body_names;
treeInfo.r1_body_names = r1_body_names;
treeInfo.base_frame = 'base_frame';
end

function add_fixed_body(robot, name, T, parent)
b = rigidBody(name);
j = rigidBodyJoint([name '_joint'], 'fixed');
setFixedTransform(j, T);
b.Joint = j;
addBody(robot, b, parent);
end
