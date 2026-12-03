#!/usr/bin/env python3
"""AVISO_CAIXAS (28/11): mostra as caixas identificadas, uma coluna por cor, na ordem recebida.
Uso: python3 aviso_caixas.py MESA VERMELHA AZUL   (clique ou Esc fecha; some em 20 s)"""
import sys
import tkinter as tk

mesa, nomes = sys.argv[1], sys.argv[2:]
tons = {'VERMELHA': '#d32f2f', 'AZUL': '#1565c0'}
r = tk.Tk()
r.title('CORES IDENTIFICADAS')
w, h = r.winfo_screenwidth(), r.winfo_screenheight()
lw, lh = int(w * 0.9), int(h * 0.85)
r.geometry('%dx%d+%d+%d' % (lw, lh, (w - lw) // 2, (h - lh) // 2))
r.configure(bg='black')
r.attributes('-topmost', True)
tk.Label(r, text='CORES IDENTIFICADAS na %s' % mesa, bg='black', fg='white',
         font=('DejaVu Sans', max(30, h // 22), 'bold')).pack(pady=20)
linha = tk.Frame(r, bg='black')
linha.pack(expand=True, fill='both', padx=10, pady=(0, 10))
linha.rowconfigure(0, weight=1)
for i, nome in enumerate(nomes):
    tk.Label(linha, text='CONTÊINER\n%s' % {'VERMELHA': 'VERMELHO'}.get(nome, nome), bg=tons.get(nome, '#616161'), fg='white',
             font=('DejaVu Sans', max(30, h // 22), 'bold'), width=1).grid(row=0, column=i, sticky='nsew', padx=5)
    linha.columnconfigure(i, weight=1, uniform='col')
r.bind('<Escape>', lambda e: r.destroy())
r.bind_all('<Button-1>', lambda e: r.destroy())
r.after(20000, r.destroy)
r.lift()
r.mainloop()
