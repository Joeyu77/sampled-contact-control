function [mass,J,M,points] = ur16eAxisModel(file,q,normal)
% Local normal apparent mass of a freely responding, unloaded rigid arm.
% Read the world -> tool0 chain, including fixed joints and inertial frames.
q = q(:); normal = normal(:);
assert(numel(q)==6 && numel(normal)==3 && abs(norm(normal)-1)<1e-10);
bodies=readChain(file);
R=eye(3); p=zeros(3,1); axes=zeros(3,6); origins=axes;
M=zeros(6); n=0; points=zeros(3,numel(bodies)+1);
for i=1:numel(bodies)
    body=bodies(i);
    shift=R*body.xyz;
    p=p+shift; R=R*body.R;
    if body.rotates
        n=n+1;
        axes(:,n)=R(:,3); origins(:,n)=p;
        R=R*rotation([0;0;q(n)]);
    end
    points(:,i+1)=p;
    if n==0 || body.mass==0, continue; end
    shift=R*body.cog;
    W=axes(:,1:n); V=cross(W,p+shift-origins(:,1:n),1);
    I=R*body.I*R';
    M(1:n,1:n)=M(1:n,1:n)+body.mass*(V'*V)+W'*I*W;
end
assert(n==6);
J=cross(axes,p-origins,1);
[~,flag]=chol(M);
assert(flag==0,'Joint mass matrix must be positive definite');
row=normal'*J;
mass=1/(row*(M\row'));
assert(isfinite(mass) && mass>0);
end

function bodies=readChain(file)
persistent cachedFile cachedDate cachedBodies
info=dir(file);
if isequal(file,cachedFile) && isequal(info.datenum,cachedDate)
    bodies=cachedBodies; return
end
doc = xmlread(file);
joints = doc.getElementsByTagName('joint');
links = doc.getElementsByTagName('link');
chain = {};
name = 'tool0';
while ~strcmp(name,'world')
    found = false;
    for i=1:joints.getLength()
        j = joints.item(i-1);
        if strcmp(name,attr(first(j,'child'),'link'))
            chain = [{j},chain]; %#ok<AGROW>
            name = attr(first(j,'parent'),'link');
            found = true;
            break
        end
    end
    assert(found,'Broken joint chain');
end
blank=struct('xyz',zeros(3,1),'R',eye(3),'rotates',false,...
    'mass',0,'cog',zeros(3,1),'I',zeros(3));
bodies=repmat(blank,numel(chain),1);
for i=1:numel(chain)
    joint = chain{i};
    origin = first(joint,'origin');
    bodies(i).xyz=vec(origin,'xyz');
    bodies(i).R=rotation(vec(origin,'rpy'));
    if strcmp(attr(joint,'type'),'revolute')
        axis = vec(first(joint,'axis'),'xyz');
        assert(norm(axis-[0;0;1])<1e-12,'Expected UR revolute Z axis');
        bodies(i).rotates=true;
    end
    child = attr(first(joint,'child'),'link');
    for k=1:links.getLength()
        link = links.item(k-1);
        if strcmp(attr(link,'name'),child), break; end
    end
    inertials = link.getElementsByTagName('inertial');
    if inertials.getLength()==0, continue; end
    inertial = inertials.item(0);
    massLink = str2double(attr(first(inertial,'mass'),'value'));
    cog = first(inertial,'origin');
    bodies(i).mass=massLink;
    bodies(i).cog=vec(cog,'xyz');
    Ri=rotation(vec(cog,'rpy'));
    tensor = first(inertial,'inertia');
    v = @(s) str2double(attr(tensor,s));
    Ic = [v('ixx'),v('ixy'),v('ixz');v('ixy'),v('iyy'),v('iyz');v('ixz'),v('iyz'),v('izz')];
    bodies(i).I=Ri*Ic*Ri';
end
cachedFile=file; cachedDate=info.datenum; cachedBodies=bodies;
end

function x = first(parent,tag)
nodes = parent.getElementsByTagName(tag);
x = nodes.item(0);
end
function s = attr(node,key)
s = char(node.getAttribute(key));
end
function x = vec(node,key)
x = sscanf(attr(node,key),'%f');
end
function R = rotation(rpy)
c = cos(rpy); s = sin(rpy);
Rx = [1 0 0;0 c(1) -s(1);0 s(1) c(1)];
Ry = [c(2) 0 s(2);0 1 0;-s(2) 0 c(2)];
Rz = [c(3) -s(3) 0;s(3) c(3) 0;0 0 1];
R = Rz*Ry*Rx;
end
