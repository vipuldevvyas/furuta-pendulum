function C = deck_colors()
%DECK_COLORS  One palette for the graphs and the slides.
%   RGB triples (0..1) for MATLAB, and .hex.<name> strings ('#RRGGBB') for the PPT API.
hex.slate  = '#1B2631';   % dark background / main text
hex.copper = '#C2671F';   % accent: measured data, key numbers
hex.teal   = '#1F7A8C';   % secondary: fits, model, controller
hex.muted  = '#5D6D7E';   % captions
hex.grid   = '#D5DBDF';
hex.card   = '#F2F4F6';   % light card tint
hex.cutint = '#FBEFE5';   % copper tint
hex.tltint = '#E4F1F3';   % teal tint
hex.white  = '#FFFFFF';
hex.ondark = '#C9D3DC';   % secondary text on dark
f = fieldnames(hex);
for k = 1:numel(f)
    h = hex.(f{k});
    C.(f{k}) = [hex2dec(h(2:3)) hex2dec(h(4:5)) hex2dec(h(6:7))]/255;
end
C.hex = hex;
end
