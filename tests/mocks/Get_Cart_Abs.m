function Pos = Get_Cart_Abs(~)
    s = mock_state('get'); Pos = [s.xyz; s.wpr];
end
