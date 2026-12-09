function [B_lon, B_lat] = extractB(B)
    
    B_lon = B([4 6 11 8 3],[1 4]);
    B_lat = B([5 10 12 7 9],[2 3]);
end