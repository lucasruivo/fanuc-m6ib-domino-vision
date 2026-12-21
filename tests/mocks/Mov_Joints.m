function Mov_Joints(~,j1,j2,j3,j4,j5,j6,~,~,~)
    s = mock_state('get'); s.j = [j1 j2 j3 j4 j5 j6]; mock_state('set', s); mock_state('log','JOINTS');
end
