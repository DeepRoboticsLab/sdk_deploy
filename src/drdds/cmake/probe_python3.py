import os, sys, sysconfig
vi = sys.version_info
inc = sysconfig.get_path('include') or ''
libdir = sysconfig.get_config_var('LIBDIR') or ''
ldlib = sysconfig.get_config_var('LDLIBRARY') or ''
soabi = sysconfig.get_config_var('SOABI') or ''
ext = sysconfig.get_config_var('EXT_SUFFIX') or ''
lib = os.path.join(libdir, ldlib) if (libdir and ldlib) else ''
if lib and not os.path.exists(lib):
    lib = ''
np_inc, np_ver = '', ''
try:
    import numpy
    np_inc = numpy.get_include()
    np_ver = getattr(numpy, '__version__', '')
except Exception:
    pass
print('|'.join([f'{vi.major}.{vi.minor}.{vi.micro}', str(vi.major), str(vi.minor), str(vi.micro), inc, libdir, lib, soabi, ext, np_inc, np_ver]))
