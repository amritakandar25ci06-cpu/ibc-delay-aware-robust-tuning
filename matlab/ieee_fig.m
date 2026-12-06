function fig = ieee_fig(w_in, h_in)
%IEEE_FIG  New figure sized for an IEEE column (3.5 in) with 8-pt Times.
if nargin < 1, w_in = 3.5; end
if nargin < 2, h_in = 2.4; end
fig = figure('Units','inches','Position',[1 1 w_in h_in],'Color','w');
set(fig, 'DefaultAxesFontName','Times New Roman', 'DefaultAxesFontSize',8, ...
    'DefaultTextFontName','Times New Roman', 'DefaultTextFontSize',8, ...
    'DefaultLineLineWidth',1, 'DefaultAxesLineWidth',0.5);
end
