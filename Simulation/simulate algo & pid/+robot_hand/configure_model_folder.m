function configure_model_folder(model)
% A saved model may be opened directly from a MATLAB installation folder.
callback = join([
    "if startsWith(lower([pwd filesep]),lower([matlabroot filesep]))"
    "    rhModelFolder = fileparts(get_param(bdroot,'FileName'));"
    "    cd(rhModelFolder);"
    "    clear rhModelFolder"
    "end"],newline);
set_param(model,'PostLoadFcn',char(callback));
end
