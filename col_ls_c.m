function col = col_ls_c(r, cx, cy, xi, yi, xf, yf, len)
    %https://www.jeffreythompson.org/collision-detection/line-circle.php
    i1 = pointCircle(r, cx, cy, xi, yi);
    i2 = pointCircle(r, cx, cy, xf, yf);
    if i1 || i2
        col = true;
        return;
    end

    dot = ( ((cx-xi)*(xf-xi)) + ((cy-yi)*(yf-yi)) ) / (len*len);
    closestX = xi + (dot * (xf-xi));
    closestY = yi + (dot * (yf-yi));
    if linePoint(xi,yi,xf,yf, closestX, closestY, len) == false
        col = false;
        return;
    end
    dis = dist(cx, cy, closestX, closestY);
    if dis <= r
        col = true;
    else
        col = false;
    end
end


function res = pointCircle(r, cx, cy, x, y)
    dis = dist(cx, cy, x, y);
    if dis <= r
        res = true;
    else
        res = false;
    end
end

function res = linePoint(xi, yi, xf, yf, px, py, len)
    d1 = dist(px,py, xi,yi);
    d2 = dist(px,py, xf,yf);
    buffer = 0.1;
    if d1+d2 >= len-buffer && d1+d2 <=  len+buffer
        res = true;
    else
        res = false;
    end
end

function d = dist(xi, yi, xf, yf)
    dX = xf-xi;
    dY = yf-yi;
    d = sqrt(dX*dX+dY*dY);
end
