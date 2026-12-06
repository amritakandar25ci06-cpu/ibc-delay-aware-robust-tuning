function save_fig(fig, base)
%SAVE_FIG  Export as vector PDF (for LaTeX) and 600-dpi PNG.
exportgraphics(fig, [base '.pdf'], 'ContentType', 'vector');
exportgraphics(fig, [base '.png'], 'Resolution', 600);
end
