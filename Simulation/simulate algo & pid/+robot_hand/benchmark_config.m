function b = benchmark_config(outputDir)
% Common protocol for the saved box and cylinder plants.
root = fileparts(fileparts(mfilename('fullpath')));
if nargin == 0 || isempty(outputDir)
    outputDir = fullfile(root,'control_benchmark_results');
end
if ~isfolder(outputDir)
    mkdir(outputDir);
end
[~,b.outputDir] = fileattrib(outputDir);
b.outputDir = b.outputDir.Name;
b.root = root;
b.sourceDir = fullfile(root,'simulation_results', ...
    'grasp_r78.43mm_b126.5mm_thumb-80deg_x-14_y195_z170');
b.shapes = ["Box" "Cylinder"];
b.sources = ["robohand_hop_b126p5_d126p5_h250_gm80_xm14_y195_z170" ...
    "robohand_tru_r78p43_gm80_xm14_y195_z170"];
b.models = ["bench_grasp_box" "bench_grasp_cylinder"];
b.variants = ["On/Off" "Discrete PID" "Filtered PID"];
b.ts = 0.02;
b.closeTime = 0.5;
b.positionGains = [15 9 0.06];
b.alphaADC = 0.22;
b.alphaD = 0.25;
b.forceDeadbandADC = 25;
b.angleDeadband = 0.25;
b.approachDegPerSec = 110;
b.nearContactDegPerSec = 45;
b.contactN = 0.25;
b.tuning = struct('name',"Tuning",'times',b.closeTime,'targets',1.5, ...
    'stopTime',4.50,'loadTime',4.00,'loadN',0,'mode',1);
b.tracking = struct('name',"Step tracking",'times',[b.closeTime 3.00 5.50], ...
    'targets',[1.0 2.5 1.5],'stopTime',8.00,'loadTime',4.00,'loadN',0,'mode',1);
b.disturbance = struct('name',"Load disturbance",'times',b.closeTime,'targets',1.5, ...
    'stopTime',7.5,'loadTime',4.00,'loadN',0.05*9.81,'mode',1);
b.position = struct('name',"Free position",'times',[b.closeTime 2.00], ...
    'targets',[25 10],'stopTime',3.5,'loadTime',3.00,'loadN',0,'mode',0);
end
