"""Exploratory H2 interactions. Separate from the locked 10-seed groups."""
from run_moving_pairs import main, trials


def interactions():
    base = next(p for p in trials() if p['condition']==30)
    for i,delay in enumerate((0.,.1,.3)):
        for j,offset in enumerate((-.05,.05,-.1,.1)):
            for k,rate in enumerate((1.57,.8)):
                for taper in (True,False):
                    for start in (1,0,-1):
                        for side in (1,-1):
                            yield base | dict(condition=100+i*8+2*j+k,group='interaction',
                                              delay=delay,offset=offset,rate=rate,initial=start,
                                              side=side,taper=taper)


if __name__=='__main__':
    main(interactions)
