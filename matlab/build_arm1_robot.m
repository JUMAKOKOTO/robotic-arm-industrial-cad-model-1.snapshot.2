%% Create 6-DOF rigidBodyTree
robot = rigidBodyTree("DataFormat","column","MaxNumBodies",7);

% Physical arm order:
% J1 = smiData joint 1
% J2 = smiData joint 5
% J3 = smiData joint 6
% J4 = smiData joint 3
% J5 = smiData joint 2
% J6 = smiData joint 4

jointIdx = [1 5 6 3 2 4];
Bidx     = [1 9 11 5 3 7];
Fidx     = [2 10 12 6 4 8];

parentName = robot.BaseName;

for i = 1:6

    body = rigidBody("link" + i);
    joint = rigidBodyJoint("J" + i,"revolute");

    % CAD Base-side transform
    TB = cadTransform(smiData.RigidTransform(Bidx(i)));

    % CAD Follower-side transform
    TF = cadTransform(smiData.RigidTransform(Fidx(i)));

    % Transform from parent body frame to child body frame
    % at q = 0
    Tfixed = TB / TF;

    setFixedTransform(joint,Tfixed);

    body.Joint = joint;
    addBody(robot,body,parentName);

    parentName = body.Name;
end

showdetails(robot)

figure
show(robot,homeConfiguration(robot));
axis equal


function T = cadTransform(rt)

    % mm -> m
    p = rt.translation(:)' / 1000;

    angle = rt.angle;
    axisVector = rt.axis(:)';

    % Handle zero rotation safely
    if abs(angle) < 1e-12
        R = eye(3);
    else
        axisVector = axisVector / norm(axisVector);
        R = axang2rotm([axisVector angle]);
    end

    T = eye(4);
    T(1:3,1:3) = R;
    T(1:3,4) = p';
end