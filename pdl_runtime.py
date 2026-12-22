"""Bounded PDL-2 interpreter for the simulated arm. No Python evaluation or hardware I/O."""
import math
import operator
import re
from datetime import datetime
from pathlib import PureWindowsPath
from tempfile import mkdtemp

ID = r'[A-Z][A-Z0-9_]*'
TOKEN = re.compile(r"\s*('(?:''|[^'])*'|--.*|\$?[A-Za-z][A-Za-z0-9_]*|(?:\d+(?:\.\d*)?|\.\d+)(?:[Ee][+-]?\d+)?|:=|::|<>|>=|<=|[-+*/=<>.,:(){}\[\]])")
OPS = {'=':operator.eq, '<>':operator.ne, '<':operator.lt, '>':operator.gt,
       '<=':operator.le, '>=':operator.ge, '+':operator.add, '-':operator.sub,
       '*':operator.mul, '/':operator.truediv, 'AND':operator.and_, 'OR':operator.or_}
PREC = {'OR':1,'AND':2,'=':3,'<>':3,'<':3,'>':3,'<=':3,'>=':3,
        '+':4,'-':4,'*':5,'/':5}
WAIT = object()


def tokenize(line):
    pos=0
    tokens=[]
    while pos<len(line):
        match=TOKEN.match(line,pos)
        if not match:
            raise SyntaxError(f'неожиданный символ {line[pos:].strip()[:18]}')
        word=match[1]
        if word.startswith('--'):
            break
        tokens.append(word if word.startswith("'") else word.upper())
        pos=match.end()
    return tokens


class Parser:
    def __init__(self,source):
        self.code=[]
        self.types={'$PROG_SPD_OVR':'INTEGER','$CNFG_CARE':'BOOLEAN'}
        self.constants=set()
        self.blocks=[]
        self.labels={}
        self.jumps=[]
        self.phase='program'
        self.line=0
        self.dynamic=False
        if len(source)>500000:
            raise ValueError('SIM-130 · слишком большой файл PDL')
        try:
            for self.line,raw in enumerate(source.lstrip('\ufeff').splitlines(),1):
                self.tokens=tokenize(raw.strip())
                if not self.tokens:
                    continue
                if len(self.tokens)>180:
                    raise SyntaxError('слишком длинная инструкция')
                self.statement()
                if self.tokens:
                    raise SyntaxError('лишний фрагмент '+self.tokens[0])
            if self.phase!='end':
                raise SyntaxError('ожидается END '+getattr(self,'name','имя'))
            for index,name in self.jumps:
                self.line=self.code[index][0]
                if name not in self.labels:
                    raise SyntaxError('неизвестная метка '+name)
                self.code[index][2]=self.labels[name]
        except SyntaxError as exc:
            raise SyntaxError(f'строка {self.line}: {exc}') from None

    def peek(self):
        return self.tokens[0] if self.tokens else ''

    def take(self,word=None):
        if not self.tokens or word and self.peek()!=word:
            raise SyntaxError('ожидается '+(word or 'значение'))
        return self.tokens.pop(0)

    def accept(self,word):
        if self.peek()==word:
            self.take()
            return True
        return False

    def ident(self,declared=False):
        name=self.take()
        if not re.fullmatch(ID,name):
            raise SyntaxError('ожидается имя')
        if declared and name not in self.types:
            raise SyntaxError('не объявлено '+name)
        return name

    def declare(self,name,kind):
        if name in self.types or name in ('TRUE','FALSE','NL','ARM_JNTP'):
            raise SyntaxError('повторное или недопустимое имя '+name)
        self.types[name]=kind

    def expr(self,level=1):
        token=self.take()
        if token in ('+','-','NOT'):
            left=('unary',token,self.expr(6))
        elif token=='(':
            left=self.expr()
            self.take(')')
        elif token in ('TRUE','FALSE','NL'):
            left={'TRUE':True,'FALSE':False,'NL':'\n'}[token]
        elif token.startswith("'"):
            left=token[1:-1].replace("''","'")
        elif token[0] in '0123456789.':
            try:
                left=float(token)
            except ValueError:
                raise SyntaxError('ожидается число') from None
        elif token=='ARM_JNTP':
            self.take('(')
            left=('position',self.expr())
            self.take(')')
            self.dynamic=True
        elif token=='$CRNT_DATA':
            self.take('[')
            arm=self.expr()
            self.take(']')
            self.take('.')
            self.take('MTR_CURR')
            left=('current',arm)
            self.dynamic=True
        elif token in self.types:
            left=('var',token)
        else:
            raise SyntaxError('неизвестная переменная или функция '+token)
        if self.accept('['):
            left=('index',left,self.expr())
            self.take(']')
        while PREC.get(self.peek(),0)>=level:
            op=self.take()
            left=('binary',op,left,self.expr(PREC[op]+1))
        return left

    def args(self,end):
        values=[self.expr()]
        while self.accept(','):
            values.append(self.expr())
        self.take(end)
        return values

    def emit(self,op,*args):
        self.code.append([self.line,op,*args])
        return len(self.code)-1

    def block(self,kind):
        if not self.blocks or self.blocks[-1][0]!=kind:
            raise SyntaxError('нет открытого блока '+kind)
        return self.blocks.pop()[1]

    def statement(self):
        if self.phase=='program':
            self.take('PROGRAM')
            self.name=self.ident()
            if self.accept('PROG_ARM'):
                self.take('=')
                if self.take()!='1':
                    raise ValueError(f'SIM-131 · строка {self.line}: доступен только PROG_ARM = 1')
            self.phase='header'
            return
        if self.phase=='end':
            raise SyntaxError('текст после END')
        if self.phase!='body':
            if self.accept('BEGIN'):
                self.phase='body'
                return
            if self.peek() in ('CONST','VAR'):
                self.phase=self.take()
                if not self.tokens:
                    return
            if self.phase=='CONST':
                name=self.ident()
                self.take('=')
                value=self.expr()
                self.declare(name,'CONST')
                self.constants.add(name)
                self.emit('set',name,None,value)
            elif self.phase=='VAR':
                names=[self.ident()]
                while self.accept(','):
                    names.append(self.ident())
                self.take(':')
                kind=self.take()
                if kind not in ('REAL','INTEGER','BOOLEAN','JOINTPOS','FILE'):
                    raise SyntaxError('неподдерживаемый тип '+kind)
                for name in names:
                    self.declare(name,kind)
            else:
                raise SyntaxError('ожидается CONST, VAR или BEGIN')
            return
        if len(self.tokens)>1 and self.tokens[1] in ('::',':'):
            name=self.ident()
            self.take()
            if name in self.labels:
                raise SyntaxError('повторная метка '+name)
            self.labels[name]=len(self.code)
            if not self.tokens:
                return
        word=self.take()
        if word=='END':
            if self.blocks:
                raise SyntaxError('ожидается END'+self.blocks[-1][0])
            self.take(self.name)
            self.phase='end'
        elif word=='MOVE':
            linear=self.accept('LINEAR')
            if not linear:
                self.accept('JOINT')
            self.take('TO')
            if self.accept('{'):
                dest=('joints',self.args('}'))
            elif self.accept('POS'):
                self.take('(')
                dest=('cart',self.args(')'))
            else:
                dest=('jointvar',self.expr())
            advance=self.accept('ADVANCE')
            self.dynamic |= advance
            self.emit('move',dest,linear,advance)
        elif word=='DELAY':
            self.emit('delay',self.expr())
        elif word in ('IF','WHILE','FOR'):
            if word=='FOR':
                name=self.ident(True)
                if self.types[name]!='INTEGER':
                    raise SyntaxError('счётчик FOR должен быть INTEGER')
                self.take(':=')
                start=self.expr()
                direction=self.take()
                if direction not in ('TO','DOWNTO'):
                    raise SyntaxError('ожидается TO или DOWNTO')
                end=self.expr()
                self.emit('set',name,None,start)
                cond=('binary','<=' if direction=='TO' else '>=',('var',name),end)
            else:
                cond=self.expr()
            self.take('THEN' if word=='IF' else 'DO')
            index=self.emit('test',None,cond)
            if word=='FOR':
                self.code[index].extend([name,1 if direction=='TO' else -1])
            self.blocks.append((word,index))
        elif word=='ELSE':
            index=self.block('IF')
            if self.code[index][1]!='test':
                raise SyntaxError('повторный ELSE')
            new=self.emit('jump',None)
            self.code[index][2]=new+1
            self.blocks.append(('IF',new))
        elif word in ('ENDIF','ENDFOR','ENDWHILE'):
            index=self.block(word[3:])
            if word=='ENDFOR':
                name,step=self.code[index][4:]
                self.emit('set',name,None,('binary','+',('var',name),step))
            if word!='ENDIF':
                self.emit('loop',index)
            self.code[index][2]=len(self.code)
        elif word=='GOTO':
            self.jumps.append((self.emit('jump',None),self.ident()))
        elif word in ('OPEN','CLOSE','WRITE'):
            self.dynamic=True
            if word!='WRITE':
                self.take('FILE')
            name=self.ident(True)
            if self.types[name] not in ('FILE','INTEGER'):
                raise SyntaxError('для файла нужен INTEGER или FILE')
            args=[]
            if word!='CLOSE':
                self.take('(')
                args=self.args(')')
            if word=='OPEN' and len(args)!=2:
                raise SyntaxError('ожидаются имя файла и режим')
            self.emit(word,name,args)
        elif word in self.types and word not in self.constants:
            sub=None
            if self.accept('['):
                sub=self.expr()
                self.take(']')
                if self.types[word]!='JOINTPOS':
                    raise SyntaxError('индекс доступен для JOINTPOS')
            self.take(':=')
            self.emit('set',word,sub,self.expr())
        else:
            raise SyntaxError('неподдерживаемая инструкция или имя '+word)


def numeric(value):
    if type(value) not in (int,float) or not math.isfinite(value):
        raise ValueError('ожидается конечное число')
    return value


def integer(value):
    if not float(numeric(value)).is_integer() or not -2147483648<=value<=2147483647:
        raise ValueError('ожидается INTEGER в диапазоне 32 бит')
    return int(value)


def axis(value):
    if not 1<=integer(value)<=4:
        raise ValueError('индекс оси вне 1…4')
    return int(value)-1


class Machine:
    """One execution context. A preview uses synthetic endpoints and no filesystem."""
    def __init__(self,program,app,preview=False):
        self.program=program
        self.app=app
        self.preview=preview
        self.pc=0
        self.variables={'$PROG_SPD_OVR':80,'$CNFG_CARE':True}
        self.files={}
        self.folder=None
        self.size=0
        self.budget=30000 if preview else 1000000
        self.line=0
        self.moving=False
        self.advance=False
        self.wait_ticks=0

    def value(self,node):
        if not isinstance(node,tuple):
            return node
        op,arg,*rest=node
        if op=='var':
            if arg not in self.variables:
                raise ValueError('SIM-105 · не задана переменная '+arg)
            return self.variables[arg]
        if op=='index':
            vector=self.value(arg)
            if not isinstance(vector,tuple):
                raise ValueError('требуется вектор осей')
            return vector[axis(self.value(rest[0]))]
        if op in ('current','position'):
            if integer(self.value(arg))!=1:
                raise ValueError('доступен только манипулятор 1')
            return self.position if op=='position' else self.currents
        if op=='unary':
            value=self.value(rest[0])
            if arg=='NOT':
                return not value
            return numeric(value)*(-1 if arg=='-' else 1)
        a,b=map(self.value,rest)
        if arg in ('+','-','*','/'):
            return numeric(OPS[arg](float(numeric(a)),float(numeric(b))))
        return OPS[arg](a,b)

    def assign(self,name,index,value):
        kind=self.program.types[name]
        if index is not None:
            pos=list(self.variables.get(name,self.position))
            pos[axis(self.value(index))]=numeric(value)
            value=tuple(pos)
        if kind=='INTEGER':
            value=integer(value)
        elif kind=='REAL':
            value=float(numeric(value))
        elif kind=='BOOLEAN' and not isinstance(value,bool):
            raise ValueError('ожидается BOOLEAN')
        elif kind=='JOINTPOS' and not isinstance(value,tuple):
            raise ValueError('ожидается JOINTPOS')
        if name=='$PROG_SPD_OVR' and not 1<=value<=100:
            raise ValueError('SIM-103 · скорость вне 1…100 %')
        self.variables[name]=value

    def file_op(self,op,name,args):
        if op=='OPEN':
            filename,mode=args
            if not isinstance(filename,str) or not isinstance(mode,str) or mode.upper() not in ('W','WA','A'):
                raise ValueError('OPEN FILE поддерживает W, WA и A')
            filename=PureWindowsPath(filename).name
            if (not re.fullmatch(r'[\w .-]{1,120}\.(?:txt|csv|log|dat)',filename,re.I)
                    or PureWindowsPath(filename).is_reserved()):
                raise ValueError('используйте имя файла .txt, .csv, .log или .dat')
            if not self.preview:
                if self.folder is None:
                    if not self.app.log_dir:
                        raise ValueError('папка логов недоступна')
                    from pathlib import Path
                    self.folder=Path(mkdtemp(prefix=datetime.now().strftime('PDL_%Y%m%d_%H%M%S_'),dir=self.app.log_dir))
                    self.app.pdl_folder=self.folder
                    self.app._event('Результаты PDL · '+str(self.folder))
                path=self.folder/filename
                if path.is_symlink():
                    raise ValueError('ссылка вместо файла')
                with path.open('w' if mode.upper()=='W' else 'a',encoding='utf-8'):
                    pass
                self.files[name]=path
            else:
                self.files[name]=filename
            self.variables[name]=1
        elif name not in self.files:
            raise ValueError('файл не открыт · '+name)
        elif op=='CLOSE':
            del self.files[name]
        else:
            text=''.join(f'{v:.9g}' if isinstance(v,float) else str(v) for v in args)
            self.size+=len(text.encode('utf-8'))
            if self.size>16*1024*1024:
                raise ValueError('лимит вывода 16 МБ')
            if not self.preview:
                path=self.files[name]
                if path.is_symlink():
                    raise ValueError('ссылка вместо файла')
                with path.open('a',encoding='utf-8') as stream:
                    stream.write(text)

    def motion(self,dest,linear,advance):
        kind,expr=dest
        line=f'строка {self.line}'
        if kind=='cart':
            args=list(map(self.value,expr))
            if len(args)!=7 or args[3:]!=[0,0,0,'']:
                raise ValueError("SIM-107 · требуется POS(x,y,z,0,0,0,'')")
            q=self.app._cart(list(map(numeric,args[:3])),line)
        else:
            if linear:
                raise ValueError('LINEAR требует POS')
            if kind=='joints':
                q=tuple(numeric(self.value(item)) for item in expr)
                q+=self.position[len(q):]
            else:
                q=self.value(expr)
                if not isinstance(q,tuple):
                    raise ValueError('требуется JOINTPOS')
            q=self.app._checked(q,line)
        self.advance=advance
        self.moving=True
        return q,self.variables['$PROG_SPD_OVR'],linear

    def tick(self,position,currents):
        self.position=tuple(map(float,position))
        self.currents=tuple(map(float,currents))
        try:
            return self.run_slice()
        except (ValueError,TypeError,ArithmeticError,OSError) as exc:
            msg=str(exc)
            code='SIM-132'
            if msg.startswith('SIM-') and ' · ' in msg:
                code,msg=msg.split(' · ',1)
            raise ValueError(f'{code} · строка {self.line}: {msg}') from None

    def run_slice(self):
        if self.wait_ticks:
            self.wait_ticks-=1
            if self.wait_ticks:
                return WAIT
        code=self.program.code
        # A blocking MOVE waits for the physical model to settle. ADVANCE lets
        # feedback statements run during the move, one WHILE pass per tick.
        if self.moving and not self.advance:
            return WAIT
        for _ in range(512):
            if self.pc>=len(code):
                return WAIT if self.moving else None
            self.line,op,*args=code[self.pc]
            if op=='move' and self.moving:
                return WAIT
            self.budget-=1
            if self.budget<0:
                raise ValueError('SIM-133 · превышен лимит инструкций, проверьте условия выхода')
            self.pc+=1
            if op=='set':
                self.assign(args[0],args[1],self.value(args[2]))
            elif op=='test':
                if not self.value(args[1]):
                    self.pc=args[0]
            elif op in ('jump','loop'):
                backwards=args[0]<self.pc
                self.pc=args[0]
                if backwards:
                    return WAIT
            elif op=='move':
                return self.motion(*args)
            elif op=='delay':
                ms=integer(self.value(args[0]))
                if ms<0:
                    raise ValueError('SIM-108 · неверная задержка в мс')
                if self.moving:
                    self.wait_ticks=math.ceil(ms/20)
                    return WAIT
                self.advance=False
                self.moving=True
                return None,ms/1000,False
            else:
                self.file_op(op,args[0],list(map(self.value,args[1])))
        return WAIT


class Plan(list):
    """Preview for path/energy panels. Runtime re-evaluates feedback-dependent code."""
    def __init__(self,source,app):
        super().__init__()
        self.program=Parser(source)
        vm=Machine(self.program,app,preview=True)
        r=app.get_current_robot()
        q=tuple(j['angle'] for j in r.joints) if r else (0.,)*4
        for _ in range(6000):
            action=vm.tick(q,(0.,)*4)
            if action is None:
                break
            if action is WAIT:
                vm.wait_ticks=0
                continue
            self.append(action)
            if len(self)>256:
                raise ValueError('SIM-133 · более 256 команд движения и задержек в просмотре')
            if action[0] is not None:
                q=action[0]
            vm.moving=False
        else:
            raise ValueError('SIM-133 · проверка не достигла конца программы')
        if not any(step[0] for step in self):
            raise SyntaxError('требуется хотя бы одна команда MOVE')
