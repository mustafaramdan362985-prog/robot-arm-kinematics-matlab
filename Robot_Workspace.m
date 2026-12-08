% 1. تعريف أبعاد الروابط
L_1 = 111;
L_2 = 210;
L_3 = 210;

% 2. بناء الروبوت باستخدام DH Parameters
% Link([theta d a alpha])
L(1) = Link([0 L_1 0 pi/2]);
L(2) = Link([0 0 L_2 0]);
L(3) = Link([0 0 L_3 0]);

% إنشاء موديل الروبوت
Robot = SerialLink(L, 'name', 'My Robot');

% 3. تحديد حدود الزوايا (بالرادياناً (
q_limit = [-pi, pi]; 

% 4. توليد نقاط حيز العمل (Monte Carlo Method)
num_samples = 30000; % عدد النقاط (كلما زاد زادت الدقة)
x = zeros(num_samples, 1);
y = zeros(num_samples, 1);
z = zeros(num_samples, 1);

for i = 1:num_samples
    % توليد زوايا عشوائية لكل مفصل ضمن الحدود
    q1 = q_limit(1) + (q_limit(2) - q_limit(1)) * rand;
    q2 = q_limit(1) + (q_limit(2) - q_limit(1)) * rand;
    q3 = q_limit(1) + (q_limit(2) - q_limit(1)) * rand;
    
    % حساب الكينماتيكا الأمامية (Forward Kinematics)
    T = Robot.fkine([q1 q2 q3]);
    
    % استخراج الإحداثيات (x, y, z) من مصفوفة التحويل
  
    pos = T.t; 
    x(i) = pos(1);
    y(i) = pos(2);
    z(i) = pos(3);
end

% 5. الرسم البياني
figure('Name', 'Robot Workspace Analysis');
plot3(x, y, z, '.', 'Color', [0.7 0.2 0.2], 'MarkerSize', 1);
grid on;
hold on;

% رسم شكل الروبوت في الوضع الابتدائي
Robot.plot([0 0 0]);

title('Robot Workspace (-180 to 180 degrees)');
xlabel('X (mm)');
ylabel('Y (mm)');
zlabel('Z (mm)');
axis equal;
view(3); % عرض ثلاثي الأبعاد
