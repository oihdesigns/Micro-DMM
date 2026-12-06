"""Close the board on the IPC server WITHOUT saving and reopen it from disk."""
import kipc
from route import DOC
PATH = 'C:/Users/Nick/Documents/GitHub/Micro-DMM/KiCad_Backplane/AMCs_XIAO/AMCs_XIAO_board/AMCs_XIAO_board.kicad_pcb'
c = kipc.Client()
try:
    c.call('kiapi.common.commands.CloseDocument', {'document': DOC})
except kipc.ApiError as e:
    print('close:', e)
c.call('kiapi.common.commands.OpenDocument', {'type': 'DOCTYPE_PCB', 'path': PATH})
print('reopened from disk')
