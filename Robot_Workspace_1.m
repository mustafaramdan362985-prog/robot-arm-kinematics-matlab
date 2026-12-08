% Parameters (mm)
L1 = 111;
L2 = 210;
L3 = 210;

% Define links (standard DH) - adjust 'revolute' vs 'prismatic' if لازم
L(1) = Link([0 L1 0 pi/2]);   % theta d a alpha
L(2) = Link([0 0  L2 0]);
L(3) = Link([0 0  L3 0]);

robot = SerialLink(L, 'name', 'my3DOF');

% Show DH table
robot.display();

% Sample joint space (مثال: q1,q2,q3 من -pi إلى pi)
n = 40;
q1 = linspace(-pi,pi,n);
q2 = linspace(-pi,pi,n);
q3 = linspace(-pi,pi,n);

pts = zeros(n^3,3);
idx = 1;
for i=1:n
  for j=1:n
    for k=1:n
      T = robot.fkine([q1(i) q2(j) q3(k)]);
      p = transl(T);       % [x y z]
      pts(idx,:) = p';
      idx = idx + 1;
    end
  end
end

% Plot workspace cloud
figure; scatter3(pts(:,1), pts(:,2), pts(:,3), 2, pts(:,3)); axis equal;
xlabel('X'); ylabel('Y'); zlabel('Z'); title('Workspace');

% Optional: plot robot at a configuration
robot.plot([0 0 0]);
