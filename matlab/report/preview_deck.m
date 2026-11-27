function preview_deck(S, outdir, debug)
%PREVIEW_DECK  Draws every slide of the spec to a PNG (no PowerPoint needed),
% using the same positions, fonts and sizes as build_deck. With debug = true
% each text box gets a faint red outline so overflow is easy to spot.
if nargin < 3, debug = true; end
if ~exist(outdir, 'dir'), mkdir(outdir); end
delete(fullfile(outdir, 'slide*.png'));
W = 13.333; H = 7.5;
for k = 1:numel(S)
    fig = figure('Visible', 'off', 'Units', 'inches', 'Position', [0.2 0.2 W H], 'Color', 'w', 'InvertHardcopy', 'off');
    ax = axes(fig, 'Position', [0 0 1 1]); hold(ax, 'on'); axis(ax, 'off');
    set(ax, 'XLim', [0 W], 'YLim', [0 H], 'YDir', 'reverse');
    for j = 1:numel(S{k}.el)
        e = S{k}.el{j};
        switch e.kind
            case 'rect'
                rectangle(ax, 'Position', [e.x e.y e.w e.h], 'FaceColor', rgb(e.fill), 'EdgeColor', 'none');
            case 'text'
                if ~isempty(e.o.fill)
                    rectangle(ax, 'Position', [e.x e.y e.w e.h], 'FaceColor', rgb(e.o.fill), 'EdgeColor', 'none');
                end
                tbox(fig, e.x, e.y, e.w, e.h, strjoin(e.text, newline), e.o, debug, W, H);
            case 'image'
                ia = axes(fig, 'Position', [e.x/W, 1-(e.y+e.h)/H, e.w/W, e.h/H]);
                image(ia, imread(e.file)); axis(ia, 'off');
                set(ia, 'XLimMode', 'auto'); axis(ia, 'tight');
            case 'table'
                [nr, nc] = size(e.rows); hx = e.hex;
                for r = 1:nr
                    y = e.y + (r-1)*e.rowh; x = e.x;
                    for c = 1:nc
                        o = struct('font', 'Calibri', 'size', 13, 'italic', false, 'align', 'left', 'valign', 'middle', 'fill', '');
                        if r == 1, bg = hx.slate; o.color = hx.white; o.bold = true;
                        else, if mod(r,2)==0, bg = hx.white; else, bg = hx.card; end; o.color = hx.slate; o.bold = (c == 1); end
                        rectangle(ax, 'Position', [x y e.colw(c) e.rowh], 'FaceColor', rgb(bg), 'EdgeColor', 'none');
                        tbox(fig, x, y, e.colw(c), e.rowh, e.rows{r,c}, o, debug, W, H);
                        x = x + e.colw(c);
                    end
                end
        end
    end
    set(fig, 'PaperUnits', 'inches', 'PaperPosition', [0 0 W H], 'PaperSize', [W H]);
    print(fig, fullfile(outdir, sprintf('slide%02d.png', k)), '-dpng', '-r110');
    close(fig);
end
end

function tbox(fig, x, y, w, h, str, o, debug, W, H)
ec = 'none'; if debug, ec = [1 0.75 0.75]; end
va = o.valign; if strcmp(va, 'middle'), va = 'middle'; end
fw = 'normal'; if o.bold, fw = 'bold'; end
fa = 'normal'; if o.italic, fa = 'italic'; end
annotation(fig, 'textbox', [x/W, 1-(y+h)/H, w/W, h/H], 'String', str, 'Interpreter', 'none', ...
    'FontName', o.font, 'FontSize', o.size, 'FontWeight', fw, 'FontAngle', fa, 'Color', rgb(o.color), ...
    'HorizontalAlignment', o.align, 'VerticalAlignment', va, 'EdgeColor', ec, 'LineWidth', 0.5, ...
    'Margin', 7, 'FitBoxToText', 'off');
end

function c = rgb(hex)
c = [hex2dec(hex(2:3)) hex2dec(hex(4:5)) hex2dec(hex(6:7))]/255;
end
