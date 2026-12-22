function check_setup(cfg)
% CHECK_SETUP Start-up checklist: warns about missing calibrations or conditions that
%   would make the task invalid or unsafe.
    fprintf('--- Setup check ---\n');

    if cfg.simulationMode
        fprintf('[SETUP] SIMULATION MODE: the robot will not move.\n');
    end

    levels = cfg.bank.levelsMM;
    fprintf('[SETUP] Bank support levels (mm above the table): %s\n', mat2str(levels));
    if max(levels) < cfg.bank.minLevelForA
        fprintf(['[SETUP][WARNING] No bank level >= %.0f mm: pick and place would be on (almost) the same ' ...
                 'plane and requirement A (distinct planes) is not demonstrated.\n'], cfg.bank.minLevelForA);
    else
        fprintf('[SETUP] Highest bank level %.0f mm above the placement plane (requirement A OK).\n', max(levels));
    end

    if numel(levels) > 1 && ~cfg.bank.calibrated
        fprintf(['[SETUP][WARNING] Bank levels are not calibrated (calibration/calibrate_bank_levels.m): ' ...
                 'nominal values are used.\n']);
    end

    if isempty(cfg.calibPointsMM)
        fprintf(['[SETUP][WARNING] table_homography.mat has no calibration point list: coverage of the ' ...
                 'working area cannot be checked. Re-run calibration/compute_table_homography.m.\n']);
    end
    fprintf('-------------------\n');
end
