%MAKE_DECK  Builds the progress-report PowerPoint and its PNG preview.
%   Run make_report_figs.m first (it writes the graphs and report_numbers.mat).
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..'));
load(fullfile(here, 'report_numbers.mat'), 'N');
S = deck_spec(N, fullfile(here, 'figs'));
out = fullfile(here, '..', '..', 'Furuta_Pendulum_Progress_Report.pptx');
build_deck(S, out);
preview_deck(S, fullfile(here, 'preview'), true);
