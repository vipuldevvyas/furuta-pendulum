function build_deck(S, outFile)
%BUILD_DECK  Writes the slide spec from deck_spec.m to a .pptx with the
% MATLAB Report Generator PPT API, then tidies the package:
%   - removes the empty date / footer / slide-number placeholders that the
%     Blank layout copies onto every slide (the date one shows "3/21/2019")
%   - renumbers shape ids so no two shapes on a slide share one.
import mlreportgen.ppt.*

tmpFile = [tempname '.pptx'];
p = Presentation(tmpFile);
open(p);
for k = 1:numel(S)
    sl = add(p, 'Blank');
    els = S{k}.el;
    for j = 1:numel(els)
        e = els{j};
        switch e.kind
            case 'rect'
                tb = box(e);
                tb.Style = {BackgroundColor(e.fill)};
                pa = Paragraph(' '); pa.Style = {FontSize('1pt')};
                add(tb, pa); add(sl, tb);
            case 'text'
                tb = box(e);
                if ~isempty(e.o.fill), tb.Style = {BackgroundColor(e.o.fill)}; end
                tb.VAlign = e.o.valign;
                for t = 1:numel(e.text)
                    add(tb, para(e.text{t}, e.o));
                end
                add(sl, tb);
            case 'image'
                pic = Picture(e.file);
                pic.X = in(e.x); pic.Y = in(e.y); pic.Width = in(e.w); pic.Height = in(e.h);
                add(sl, pic);
            case 'table'
                add(sl, table_(e));
        end
    end
end
close(p);
tidy(tmpFile, outFile);
delete(tmpFile);
fprintf('Wrote %s (%d slides)\n', outFile, numel(S));
end

% ----------------------------------------------------------------------
function s = in(v), s = sprintf('%.4fin', v); end

function tb = box(e)
tb = mlreportgen.ppt.TextBox();
tb.X = in(e.x); tb.Y = in(e.y); tb.Width = in(e.w); tb.Height = in(e.h);
end

function pa = para(str, o)
import mlreportgen.ppt.*
pa = Paragraph(str);
pa.Style = {FontFamily(o.font), FontSize(sprintf('%gpt', o.size)), FontColor(o.color), ...
            Bold(o.bold), Italic(o.italic), HAlign(o.align)};
end

function t = table_(e)
import mlreportgen.ppt.*
h = e.hex; rows = e.rows; [nr, nc] = size(rows);
t = Table(nc);
t.X = in(e.x); t.Y = in(e.y); t.Width = in(e.w);
cs = ColSpec.empty;
for c = 1:nc, cs(c) = ColSpec(in(e.colw(c))); end
t.ColSpecs = cs;
for r = 1:nr
    tr = TableRow(); tr.Height = in(e.rowh);
    for c = 1:nc
        te = TableEntry();
        o.font = 'Calibri'; o.size = 13; o.italic = false; o.align = 'left';
        if r == 1
            o.color = h.white; o.bold = true; bg = h.slate;
        else
            o.color = h.slate; o.bold = (c == 1);
            if mod(r, 2) == 0, bg = h.white; else, bg = h.card; end
        end
        append(te, para(rows{r, c}, o));
        te.Style = {BackgroundColor(bg), VAlign('middle')};
        append(tr, te);
    end
    append(t, tr);
end
end

function tidy(src, dst)
d = tempname; mkdir(d);
unzip(src, d);
sd = fullfile(d, 'ppt', 'slides');
f = dir(fullfile(sd, 'slide*.xml'));
for k = 1:numel(f)
    fn = fullfile(sd, f(k).name);
    x = readutf8(fn);
    x = regexprep(x, '<p:sp><p:nvSpPr><p:cNvPr id="\d+" name="(Date|Footer|Slide Number)[^"]*"/>.*?</p:sp>', '');
    parts = regexp(x, '<p:cNvPr id="\d+"', 'split');
    y = parts{1};
    for j = 2:numel(parts)
        y = [y sprintf('<p:cNvPr id="%d"', j-1) parts{j}]; %#ok<AGROW>
    end
    writeutf8(fn, y);
end
top = dir(d); top = top(~ismember({top.name}, {'.', '..'}));
zf = [tempname '.zip'];
zip(zf, {top.name}, d);
movefile(zf, dst, 'f');
rmdir(d, 's');
end

function x = readutf8(fn)
fid = fopen(fn, 'r', 'n', 'UTF-8'); x = fread(fid, '*char')'; fclose(fid);
end

function writeutf8(fn, x)
fid = fopen(fn, 'w', 'n', 'UTF-8'); fwrite(fid, x, 'char'); fclose(fid);
end
