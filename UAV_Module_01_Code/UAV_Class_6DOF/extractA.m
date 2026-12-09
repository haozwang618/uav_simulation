function [A_lon, A_lat] = extractA(A)
    
    A_lon = A([4 6 11 8 3],[4 6 11 8 3]);
    A_lat = A([5 10 12 7 9],[5 10 12 7 9]);
end