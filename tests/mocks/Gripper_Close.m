function Gripper_Close(~, g)
    mock_state('log', sprintf('CLOSE g%d', g));
end
