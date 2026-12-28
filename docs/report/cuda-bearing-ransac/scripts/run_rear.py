import experiment as e
for threshold in [16, 4]:
  for method in e.methods('tumvi-room1-rear'):
    try:
      e.one('tumvi-room1-rear', method, threshold)
    except Exception:
      import traceback
      traceback.print_exc()
e.DATASETS[:] = ['tumvi-room1-rear']
e.repeats()
print('ALL DONE', flush=True)
