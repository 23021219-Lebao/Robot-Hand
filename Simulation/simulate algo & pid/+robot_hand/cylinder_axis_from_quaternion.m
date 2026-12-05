function axis = cylinder_axis_from_quaternion(rotation)
rotation = rotation/norm(rotation);
w = rotation(1);
v = rotation(2:4).';
localZ = [0;0;1];
axis = localZ+2*cross(v,w*localZ+cross(v,localZ));
end
