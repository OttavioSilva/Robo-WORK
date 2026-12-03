#!/usr/bin/env python3
"""AVISO_TELA (26/11): janela grande colorida por alguns segundos (clique ou Esc fecha).
Uso: python3 aviso_tela.py "TITULO" "linha de baixo" [segundos] [cor]"""
import sys
import tkinter as tk

titulo = sys.argv[1] if len(sys.argv) > 1 else 'AVISO'
texto = sys.argv[2] if len(sys.argv) > 2 else ''
segundos = float(sys.argv[3]) if len(sys.argv) > 3 else 15.0
cor = sys.argv[4] if len(sys.argv) > 4 else '#00c853'
r = tk.Tk()
r.title(titulo)
w, h = r.winfo_screenwidth(), r.winfo_screenheight()
lw, lh = int(w * 0.9), int(h * 0.85)
r.geometry('%dx%d+%d+%d' % (lw, lh, (w - lw) // 2, (h - lh) // 2))
r.configure(bg=cor)
r.attributes('-topmost', True)
tk.Label(r, text=titulo, bg=cor, fg='white', font=('DejaVu Sans', max(40, h // 12), 'bold'),
         wraplength=lw - 40).pack(expand=True, side='top', pady=(40, 0))
tk.Label(r, text=texto, bg=cor, fg='white', font=('DejaVu Sans', max(24, h // 24)),
         wraplength=lw - 40).pack(expand=True, side='top', pady=(0, 40))
r.bind('<Escape>', lambda e: r.destroy())
r.bind('<Button-1>', lambda e: r.destroy())
r.after(int(segundos * 1000), r.destroy)
r.lift()
r.mainloop()
