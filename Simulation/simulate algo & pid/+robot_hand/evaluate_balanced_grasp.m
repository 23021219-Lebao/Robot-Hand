function row = evaluate_balanced_grasp(result,cfg,g,profile,mass,shape,root,outDir)
% Check the recorded solver trajectory and write its plots and inspection tables.
shape = string(shape);
[row,data] = robot_hand.balanced_grasp_report(result.logsout,cfg,g,profile,mass,shape);
name = lower(shape);
writetable(data,fullfile(outDir,name+"_balance_timeseries.csv"));
base = fullfile(root,'simulation_results','robohand_closed_loop.slx');
cad = robot_hand.balanced_geometry_audit(base,result.logsout,cfg,g,profile,shape);
writetable(cad,fullfile(outDir,name+"_cad_overlap.csv"));
row.MaxCADOverlap_mm = max(cad.CADOverlap_mm);
row.MaxHoldCADOverlap_mm = max(cad.CADOverlap_mm(cad.Time_s>=profile(1,2)));
row.PassGeometry = row.MaxCADOverlap_mm <= 0.30;
row.PassProtocol = row.Retained && row.PassGeometry && abs(row.MassError_g)<=5 && ...
    row.MaxTipBeforeClose_N<=0.05 && row.MaxWristTrackingError_deg<=0.1 && ...
    row.MaxForceReferenceStep_N<=0.075+1e-9;
robot_hand.balanced_grasp_plot(data,cad,cfg,shape,outDir);
end
