#!/usr/bin/env python3
"""Envia os dados da captura de 03/12/2026 e confirma o SHA-256 dos anexos."""
import csv
import gzip
import hashlib
import json
import os
import subprocess
import sys
import tarfile
import tempfile
from pathlib import Path

BASE=Path(__file__).resolve().parent
REPO='OttavioSilva/Robo-WORK'
TAG='dados-robo-20261203'
BLOCK=1024*1024
PART_SIZE=512*1024*1024

def gh(*args, capture=False):
    result=subprocess.run(['gh',*args,'--repo',REPO],check=True,
                          stdout=subprocess.PIPE if capture else None,text=capture)
    return result.stdout if capture else None

def api(endpoint):
    return json.loads(subprocess.check_output(['gh','api',endpoint],text=True))

def hash_file(src):
    h=hashlib.sha256()
    with src.open('rb') as f:
        for b in iter(lambda:f.read(BLOCK),b''):h.update(b)
    return h.hexdigest()

class Parts:
    def __init__(self,tmp,assets):
        self.tmp=tmp
        self.assets=assets
        self.part=None
        self.sums=[]
        self.length=0

    def check_asset(self,path,digest):
        name=path.name
        if name not in self.assets:
            gh('release','upload',TAG,str(path))
        info=next(x for x in json.loads(gh('release','view',TAG,'--json','assets',capture=True))['assets'] if x['name']==name)
        if info['size']!=path.stat().st_size:
            raise RuntimeError('Tamanho remoto divergente: '+name)
        # Versões antigas do gh não expõem o digest no JSON de release view.
        url=info['apiUrl'] if 'apiUrl' in info else info.get('url','')
        meta=api(url) if url.startswith('https://api.github.com/repos/') else None
        if meta and meta.get('digest'):
            if meta['digest']!='sha256:'+digest: raise RuntimeError('SHA-256 remoto divergente: '+name)
        else:
            with tempfile.TemporaryDirectory(dir=self.tmp) as scratch:
                gh('release','download',TAG,'--pattern',name,'--dir',scratch)
                if hash_file(Path(scratch)/name)!=digest:raise RuntimeError('SHA-256 divergente: '+name)
        self.assets.add(name)

    def complete_part(self):
        if self.part is None:return
        path=Path(self.part.name);self.part.close()
        digest=hash_file(path)
        self.check_asset(path,digest)
        self.sums.append((path.name,digest))
        print(f'{path.name} verificado',flush=True)
        path.unlink()
        self.part=None
        self.length=0

    def write(self,data):
        view=memoryview(data)
        while view:
            if self.part is None:
                self.part=(self.tmp/f'robo-20261203.tar.part-{len(self.sums)+1:04d}').open('wb')
            step=min(len(view),PART_SIZE-self.length)
            self.part.write(view[:step]);self.length+=step;view=view[step:]
            if self.length==PART_SIZE:self.complete_part()
        return len(data)

def main():
    headfile=BASE/'commit_publicado.txt'
    if headfile.is_file():
        commit=headfile.read_text().strip()
    else:
        commit=subprocess.check_output(['git','-C',str(BASE),'log','-1','--format=%H','--','dados_release.tsv.gz'],text=True).strip()
    if len(commit)!=40 or any(c not in '0123456789abcdef' for c in commit):raise ValueError('Commit inválido')
    manifest=BASE/'dados_release.tsv'
    if manifest.is_file():
        manifest_data=manifest.read_bytes()
    else:
        manifest_data=gzip.decompress((BASE/'dados_release.tsv.gz').read_bytes())
    rows=list(csv.DictReader(manifest_data.decode('utf-8').splitlines(),delimiter='\t'))
    # Testar a conexão antes de criar um anexo ou ler novamente as gravações.
    if api(f'repos/{REPO}/commits/{commit}')['sha']!=commit:raise RuntimeError('Commit não confirmado')
    existing=subprocess.run(['gh','release','view',TAG,'--repo',REPO,'--json','tagName,targetCommitish,isDraft,assets'],text=True,capture_output=True)
    if existing.returncode:
        if 'not found' not in existing.stderr.lower() and '404' not in existing.stderr:
            raise RuntimeError(existing.stderr.strip() or 'Falha ao consultar a release')
        gh('release','create',TAG,'--draft','--target',commit,'--title','Dados do robô de 03/12/2026','--notes',
           'Para restaurar, valide SHA256SUMS e concatene as partes robo-20261203.tar.part-* em ordem numérica. Extraia o tar em uma pasta vazia. O manifesto dados_release.tsv contém os caminhos relativos à pasta pessoal e o SHA-256 de cada arquivo.')
    release=json.loads(gh('release','view',TAG,'--json','tagName,targetCommitish,isDraft,assets',capture=True))
    if release['targetCommitish']!=commit:
        tagged=api(f'repos/{REPO}/commits/{TAG}')
        if tagged['sha']!=commit:raise RuntimeError('A tag já aponta para outro commit.')
    assets={x['name'] for x in release['assets']}
    with tempfile.TemporaryDirectory(prefix='robo-release-') as td:
        tmp=Path(td);target=Parts(tmp,assets)
        manifest=tmp/'dados_release.tsv';manifest.write_bytes(manifest_data)
        with tarfile.open(fileobj=target,mode='w|',format=tarfile.PAX_FORMAT) as tar:
            for row in rows:
                rel=Path(row['caminho'])
                if rel.is_absolute() or '..' in rel.parts:raise ValueError('Caminho inválido')
                src=Path.home()/rel
                link=row['tipo']=='link';size=int(row['bytes'])
                if src.is_symlink()!=link or src.lstat().st_size!=size:raise RuntimeError('Arquivo mudou: '+str(rel))
                info=tarfile.TarInfo(str(rel));info.mode=int(row['modo']);info.mtime=0
                if link:
                    dest=os.readlink(src)
                    if hashlib.sha256(os.fsencode(dest)).hexdigest()!=row['sha256']:raise RuntimeError('Link mudou: '+str(rel))
                    info.type=tarfile.SYMTYPE;info.linkname=dest;tar.addfile(info);continue
                # Validação antes do envio e durante a leitura para o tar.
                if hash_file(src)!=row['sha256']:raise RuntimeError('Conteúdo mudou: '+str(rel))
                info.size=size
                with src.open('rb') as file:
                    dig=hashlib.sha256()
                    class Reader:
                        def read(self,n):
                            b=file.read(n);dig.update(b);return b
                    tar.addfile(info,Reader())
                    if dig.hexdigest()!=row['sha256']:raise RuntimeError('Arquivo mudou durante a cópia: '+str(rel))
        target.complete_part()
        target.check_asset(manifest,hash_file(manifest))
        sums=tmp/'SHA256SUMS'
        sums.write_text(''.join(f'{h}  {n}\n' for n,h in target.sums)+f'{hash_file(manifest)}  dados_release.tsv\n')
        target.check_asset(sums,hash_file(sums))
        if release['isDraft']:gh('release','edit',TAG,'--draft=false','--latest=false')
        print('https://github.com/'+REPO+'/releases/tag/'+TAG)

if __name__=='__main__':
    try:main()
    except (RuntimeError,ValueError,OSError,subprocess.CalledProcessError) as exc:
        sys.exit(str(exc))

