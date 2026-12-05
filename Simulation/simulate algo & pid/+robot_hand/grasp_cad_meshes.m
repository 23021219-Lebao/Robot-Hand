function meshes = grasp_cad_meshes(poses)
% Register the project's matching STL surfaces to their File Solid STEP frames.
root = fileparts(fileparts(mfilename('fullpath')));
files = dir(fullfile(root,'Robot_Hand_3D','file stl','**','*.STL'));
keys = strings(0,1);
cached = struct('p',{},'faces',{});
for k = 1:numel(poses)
    [~,name] = fileparts(poses(k).step);
    stem = erase(string(name),"_Default_sldprt");
    index = find(keys == stem,1);
    if isempty(index)
        source = files(strcmpi({files.name},stem+".STL"));
        assert(isscalar(source),'Expected one matching standalone STL for %s.',stem);
        tr = stlread(fullfile(source.folder,source.name));
        p = tr.Points;
        bounds = stepVertexBounds(poses(k).step);
        stlBounds = [min(p);max(p)];
        assert(max(abs(diff(stlBounds)-diff(bounds))) < 1.2, ...
            'The STL scale or axes do not match %s.',stem);
        shift = mean(bounds-stlBounds,1);
        index = numel(keys)+1;
        keys(index,1) = stem;
        cached(index).p = (p+shift)*1e-3;
        cached(index).faces = tr.ConnectivityList;
    end
    meshes(k).part = poses(k).part; %#ok<AGROW>
    meshes(k).p = cached(index).p*poses(k).R.'+poses(k).p;
    meshes(k).faces = cached(index).faces;
end
end

function bounds = stepVertexBounds(file)
text = fileread(file);
refs = regexp(text,"VERTEX_POINT\s*\([^,#]*,\s*#(\d+)\s*\)",'tokens');
ref = string([refs{:}]);
points = regexp(text,"#(\d+)\s*=\s*CARTESIAN_POINT\s*\([^,]*,\s*\(([^)]+)\)",'tokens');
points = reshape([points{:}],2,[]).';
xyz = points(ismember(string(points(:,1)),ref),2);
assert(~isempty(xyz),'Missing CAD vertices in %s.',file);
p = cell2mat(cellfun(@(s) sscanf(s,'%f ,%f ,%f').',xyz,'UniformOutput',false));
bounds = [min(p);max(p)];
end
