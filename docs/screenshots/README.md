# TUI screenshots

The PNGs are rendered from ANSI captures of a live session (`raw/*.ansi`).
Run the TUI in a fixed-size tmux pane, capture it, then render:

```bash
tmux new-session -d -s tui -x 160 -y 48 './target/release/sim-pilot ...'
tmux send-keys -t tui C-v                      # spatial view, if wanted
tmux capture-pane -e -p -t tui > docs/screenshots/raw/NAME.ansi
uv run scripts/tui_screenshot.py docs/screenshots/raw/NAME.ansi docs/screenshots/tui-NAME.png
```

The spatial-view shots are cropped to the TARGETING pane with
`--rows 20-42 --columns 1-80`.

The renderer needs Google Chrome (headless) and draws box-drawing and braille
characters as geometry, so the panes and the spatial view stay on the grid.
