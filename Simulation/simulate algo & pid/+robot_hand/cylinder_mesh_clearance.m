function clearance = cylinder_mesh_clearance(meshes,center,axis,radius,height)
% Conservative radial clearance to triangles crossing the cylinder's axial span.
axis = axis(:)/norm(axis);
plane = null(axis.');
clearance = inf(numel(meshes),1);
for k = 1:numel(meshes)
    p = meshes(k).p-center;
    face = meshes(k).faces;
    y = reshape(p(:,1)*axis(1)+p(:,2)*axis(2)+p(:,3)*axis(3),[],1);
    dy = y(face);
    face = face(min(dy,[],2)<=height/2 & max(dy,[],2)>=-height/2,:);
    if isempty(face)
        continue
    end
    p = p*plane;
    a = p(face(:,1),:);
    b = p(face(:,2),:);
    c = p(face(:,3),:);
    s = [cross2(b-a,-a),cross2(c-b,-b),cross2(a-c,-c)];
    containsOrigin = (all(s>=-eps,2) | all(s<=eps,2)) & abs(cross2(b-a,c-a))>eps;
    d = min([edgeDistance(a,b),edgeDistance(b,c),edgeDistance(c,a)],[],2);
    d(containsOrigin) = 0;
    clearance(k) = min(d)-radius;
end
end

function x = cross2(a,b)
x = a(:,1).*b(:,2)-a(:,2).*b(:,1);
end

function d = edgeDistance(a,b)
edge = b-a;
t = max(0,min(1,-sum(a.*edge,2)./max(eps,sum(edge.^2,2))));
d = vecnorm(a+edge.*t,2,2);
end
