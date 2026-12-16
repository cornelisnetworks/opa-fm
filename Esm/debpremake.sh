#!/bin/bash
make clobber clobber_stage clobber_release
make $TL_DIR/Fd/buildFeatureDefs || exit 1

(cd ib/src/linux/startup;make opafm_src.xml) || exit 1

# make sure files from BaseFiles are in place
while read comp fn
do
	if ! echo $comp | grep HFM > /dev/null
	then
		continue
	fi
	dir=$(dirname $fn)
	bn=$(basename $fn)
	(cd $TL_DIR/$dir;make $bn) || exit 1
done < $TL_DIR/Fd/BaseFiles

