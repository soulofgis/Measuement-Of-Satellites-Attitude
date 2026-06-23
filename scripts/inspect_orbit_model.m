scriptDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(scriptDir);
modelFile = fullfile(projectRoot, "models", "orbit_ecef_submodel.slx");

open_system(modelFile);
[~, modelName] = fileparts(modelFile);

fprintf("Model: %s\n", modelName);
fprintf("StopTime: %s\n", get_param(modelName, "StopTime"));
fprintf("SolverType: %s\n", get_param(modelName, "SolverType"));
fprintf("Solver: %s\n", get_param(modelName, "Solver"));
fprintf("FixedStep: %s\n", get_param(modelName, "FixedStep"));

blocks = find_system(modelName, ...
    "SearchDepth", inf, ...
    "LookUnderMasks", "all", ...
    "FollowLinks", "on", ...
    "Type", "Block");
for k = 1:numel(blocks)
    block = blocks{k};
    fprintf("%s | %s", erase(block, modelName + "/"), get_param(block, "BlockType"));
    blockType = get_param(block, "BlockType");
    if any(strcmp(blockType, ["Constant", "Gain", "Trigonometry", "Math", "Product", "Sum"]))
        try
            fprintf(" | value=%s", get_param(block, "Value"));
        catch
        end
        try
            fprintf(" | gain=%s", get_param(block, "Gain"));
        catch
        end
        try
            fprintf(" | op=%s", get_param(block, "Operator"));
        catch
        end
    end
    fprintf("\n");
end
