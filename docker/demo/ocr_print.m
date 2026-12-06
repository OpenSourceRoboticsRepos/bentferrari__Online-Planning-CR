function ocr_print(fname)
% Print the current figure to PNG (gnuplot pngcairo) and wait for the asynchronous gnuplot pipe
% to finish writing before the caller closes the figure.
  print('-dpngcairo', fname);
  for k = 1:120
    if exist(fname, 'file') && dir(fname).bytes > 0, return; end
    pause(0.5);
  end
  printf('[demo] WARNING: %s not written\n', fname);
end
